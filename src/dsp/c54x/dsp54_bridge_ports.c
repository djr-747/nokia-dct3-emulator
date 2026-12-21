/* dsp54_bridge_ports: DSP I/O port dispatch (Unit 11 item 4).
 * Extracted verbatim from the bridge body: MCU-window helpers, port lazy
 * state, command-level comparator, slot-timer knob, COBBA channel select,
 * the periphmap ledger and the port read/write dispatch tables. */
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_tick.h"
#include "dsp54_bridge_rf_edge.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_ctsi_p0f.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp/mdi/mdi_trace.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_rf_signal_join_bridge.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_capture_trace_format.h"
#include "dsp54_ports_trace.h"
#include "dsp54_trace_range.h"
#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp/host/dsp54_irq_contract_trace.h"
#include "gsm/radio/clocks.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
#include "dsp54_bridge_prelude.h"
extern int g_rf_captrace_on;




static int ctsi_frame_counter_selected(const Dsp54BridgeCtx *bc)
{
    return bc && dsp54_bridge_rf_counter_selected(
        bc->selected_image_protocol, bc->selected_image_protocol_valid);
}

static int ctsi_rom4_profile_selected(const Dsp54BridgeCtx *bc)
{
    return bc && dsp54_bridge_rf_counter_legacy_selected(
        bc->selected_image_protocol, bc->selected_image_protocol_valid);
}

static Dsp54BridgeRfCounterStamp ctsi_counter_stamp(
    const Dsp54BridgeCtx *bc, uint64_t rtc_mono)
{
    Dsp54BridgeRfCounterStamp stamp = { 0 };

    if (!bc)
        return stamp;
    stamp.selected_protocol = bc->selected_image_protocol;
    stamp.selected_protocol_valid = bc->selected_image_protocol_valid;
    stamp.timer_enabled = (uint8_t)(bc->slottimer_knob > 0);
    stamp.active_armed = bc->rf_frame_counter.compare_armed;
    stamp.rtc_mono = rtc_mono;
    stamp.host_cycle = bc->sem.host_cycle;
    stamp.dsp_steps = bc->tick_svc.clock.dsp_steps;
    stamp.active_deadline = bc->slottimer_deadline;
    return stamp;
}

static void ctsi_counter_request_trace(
    Dsp54BridgeCtx *bc, Dsp54MachineStamp now,
    Dsp54RfCounterP01Cause cause, uint16_t old_value,
    uint16_t input_value, uint16_t effective_value,
    const Dsp54RfCounterRequestDetail *detail)
{
    Dsp54BridgeRfCounterStamp stamp;

    if (!ctsi_frame_counter_selected(bc))
        return;
    hot_env_lazy();
    stamp = ctsi_counter_stamp(bc, now.mono_cycles);
    stamp.dsp_steps = now.dsp_steps;
    dsp54_bridge_rf_counter_trace_p01(
        &bc->rf_frame_counter, stamp, cause, 0u, old_value, input_value,
        effective_value, g_hot_env.ctsi_port0f_trace, detail);
}

int dsp54_bridge_requests_selected(const Dsp54BridgeCtx *ctx)
{
    /* PA01/PA02 carry requests and their mask from the same timer block. */
    return ctsi_frame_counter_selected(ctx);
}

int dsp54_bridge_request_ports_independent(const Dsp54BridgeCtx *ctx)
{
    return ctsi_rom4_profile_selected(ctx) || dsp54_bridge_requests_selected(ctx);
}

void dsp54_bridge_interrupt(Dsp54BridgeCtx *ctx, int vec)
{
    if (!ctx || !ctx->dsp)
        return;
    dsp54_host_interrupt_native(ctx->dsp, vec);
}

static void c54x_request_fault(const Dsp54BridgeCtx *ctx,
                               Dsp54MachineStamp now,
                               Dsp54RfRequestFaultReason reason,
                               uint16_t source_bits)
{
    Dsp54RfRequestFault event;

    if (!ctx)
        return;
    event.selected_protocol = ctx->selected_image_protocol;
    event.selected_protocol_valid = ctx->selected_image_protocol_valid;
    event.reason = reason;
    event.rtc_mono = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.pending = ctx->requests.pending;
    event.source_bits = source_bits;
    dsp54_diag_rf_request_fault(&event);
    dsp54_rf_edge_fault_terminate();
}

uint16_t dsp54_bridge_requests_read_pa1(const Dsp54BridgeCtx *ctx)
{
    return dsp54_bridge_request_ports_independent(ctx)
         ? dsp54_bridge_requests_state_read_pa1(&ctx->requests) : 0u;
}

uint16_t dsp54_bridge_requests_peek_pa2(const Dsp54BridgeCtx *ctx,
                                       uint8_t *valid)
{
    if (!dsp54_bridge_request_ports_independent(ctx)) {
        if (valid)
            *valid = 0u;
        return 0u;
    }
    return dsp54_bridge_requests_state_peek_pa2(&ctx->requests, valid);
}

int dsp54_bridge_requests_read_pa2(Dsp54BridgeCtx *ctx,
                                  Dsp54MachineStamp now, uint16_t *mask)
{
    Dsp54BridgeRequestsResult status;

    if (!dsp54_bridge_request_ports_independent(ctx) || !mask)
        return 0;
    status = dsp54_bridge_requests_state_read_pa2(&ctx->requests, mask);
    if (status == DSP54_BRIDGE_REQUESTS_MASK_UNINITIALIZED) {
        c54x_request_fault(ctx, now,
                           DSP54_RF_REQUEST_FAULT_MASK_UNINITIALIZED, 0u);
        return 0;
    }
    return status == DSP54_BRIDGE_REQUESTS_OK;
}

/* The bridge owns every PA1/PA2 update. Invalidate the
 * fast admission check without resetting the sampler's edge history. */
static int g_cmdlevel_typed_dirty = 1;

void dsp54_bridge_requests_write_pa2(Dsp54BridgeCtx *ctx, uint16_t mask)
{
    if (dsp54_bridge_request_ports_independent(ctx)) {
        ctx->cmdlevel_sample_current = false;
        g_cmdlevel_typed_dirty = 1;
        dsp54_bridge_requests_state_write_pa2(&ctx->requests, mask);
        dsp54_accessory_set_mask(&ctx->accessory, mask);
    }
}

uint16_t dsp54_bridge_requests_assert(Dsp54BridgeCtx *ctx,
                                     Dsp54MachineStamp now,
                                     uint16_t source_bits)
{
    uint16_t previous = 0u;
    Dsp54BridgeRequestsResult status;

    if (!dsp54_bridge_request_ports_independent(ctx))
        return 0u;
    ctx->cmdlevel_sample_current = false;
    g_cmdlevel_typed_dirty = 1;
    status = dsp54_bridge_requests_state_assert(
        &ctx->requests, source_bits, &previous);
    if (status == DSP54_BRIDGE_REQUESTS_UNSUPPORTED_SOURCE)
        c54x_request_fault(ctx, now,
                           DSP54_RF_REQUEST_FAULT_UNSUPPORTED_SOURCE,
                           source_bits);
    return previous;
}

uint16_t dsp54_bridge_requests_ack(Dsp54BridgeCtx *ctx,
                                  uint16_t acknowledge_bits)
{
    if (!dsp54_bridge_request_ports_independent(ctx))
        return 0u;
    ctx->cmdlevel_sample_current = false;
    g_cmdlevel_typed_dirty = 1;
    return dsp54_bridge_requests_state_ack(&ctx->requests, acknowledge_bits);
}

void dsp54_bridge_requests_mcu_fiq_ack(Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      const DspFiqAckEvent *event)
{
    Dsp54RfCounterRequestDetail detail = { 0 };
    uint16_t previous;

    if (!dsp54_bridge_requests_selected(ctx) || !event ||
        !(event->written_mask & 0x02u))
        return;

    /* Experiment hypothesis: writing FIQ1's W1C bit is the MCU->DSP request
     * strobe. Preserve the separately observed cleared subset so traces show
     * whether the MCU latch actually transitioned on this write. */
    previous = dsp54_bridge_requests_assert(ctx, now, 0x0002u);
    detail.mask = dsp54_bridge_requests_peek_pa2(
        ctx, &detail.mask_valid);
    detail.fiq_ack_valid = 1u;
    detail.fiq_written_mask = event->written_mask;
    detail.fiq_cleared_mask = event->cleared_mask;
    ctsi_counter_request_trace(
        ctx, now, DSP54_RF_COUNTER_P01_CAUSE_MCU_FIQ_ACK_STROBE,
        previous, event->written_mask,
        dsp54_bridge_requests_read_pa1(ctx), &detail);

    /* The latch is independent of core run/hold state. Dispatch only when
     * this backend context is the active bridge; a held core retains the
     * request for its ordinary next CMDLEVEL evaluation. */
    if (ctx == dsp54_bridge_active_ctx())
        cmdlevel_eval(now.dsp_steps);
}

void dsp54_bridge_requests_timed_output_complete(Dsp54BridgeCtx *ctx,
                                           Dsp54MachineStamp now)
{
    Dsp54RfCounterRequestDetail detail = { 0 };
    uint16_t previous;

    if (!dsp54_bridge_requests_selected(ctx))
        return;
    previous = dsp54_bridge_requests_assert(ctx, now, 0x1000u);
    detail.mask = dsp54_bridge_requests_peek_pa2(ctx, &detail.mask_valid);
    ctsi_counter_request_trace(
        ctx, now, DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE,
        previous, 0x1000u, dsp54_bridge_requests_read_pa1(ctx), &detail);
    if (ctx == dsp54_bridge_active_ctx())
        cmdlevel_eval(now.dsp_steps);
}

static void ctsi_frame_counter_schedule(Dsp54BridgeCtx *bc,
                                       uint64_t rtc_mono,
                                       Dsp54RfCounterEqualityPolicy policy,
                                       Dsp54RfCounterOp op,
                                       uint16_t write_value,
                                       Dsp54RfCounterStatus write_status)
{
    Dsp54BridgeRfCounterSchedule schedule = { 0 };
    Dsp54RfCounterStatus status;

    if (!bc)
        return;
    if (write_status != DSP54_RF_COUNTER_OK)
        return;
    slottimer_lazy();
    hot_env_lazy();
    if (bc->sem.rf_runtime) bc->sem.rf_runtime->tail_until = 0;
    status = dsp54_bridge_rf_counter_schedule(
        &bc->rf_frame_counter, ctsi_counter_stamp(bc, rtc_mono), policy,
        g_hot_env.ctsi_port0f_trace, op, write_value, write_status,
        &schedule);
    (void)status;
    bc->slottimer_p0e_armed = schedule.p0e_armed;
    bc->slottimer_deadline = schedule.deadline_rtc_mono;
    bc->slottimer_qs = schedule.slottimer_qs;
}

/* Diagnostic trace windows are defined against the external RF contract.
 * A restored snapshot can retain a numerically in-window frame before the
 * BTS stream has re-locked; fail closed then, otherwise early polling spends
 * the finite trace quota before the handoff being observed.  This helper is
 * reached only by opt-in trace knobs and is not a timing-model input. */
static int ctsi_trace_window_matches(void)
{
    CobbaRfContractState rf;

    if (!g_hot_env.ctsi_int2_window_on)
        return 1;
    memset(&rf, 0, sizeof(rf));
    dsp54_diag_rf_contract_state(&rf);
    return rf.bts_locked != 0 &&
           rf.frame >= g_hot_env.ctsi_int2_window_lo &&
           rf.frame <= g_hot_env.ctsi_int2_window_hi;
}
/* Hardware-visible DSP-to-COBBA transmit transaction.  The resident brackets
 * exactly fifteen P27 data words with P21 control states 0x0A00 and 0x0600.
 * Keep this finite collector separate from the diagnostic observer below:
 * production stores only external port values and cannot inspect the DSP
 * producer, PC, private DARAM, descriptor, or host BTS cursor. */
static uint16_t g_p27_tx_req_stage;
static uint16_t g_p27_tx_req_valid;

void dsp54_p27_tx_trace_request_state(uint16_t *stage, uint16_t *valid)
{
    if (stage)
        *stage = g_p27_tx_req_stage;
    if (valid)
        *valid = g_p27_tx_req_valid;
}

int dsp54_p27_tx_observe(Dsp54BridgeCtx *c, uint16_t pa, uint16_t val)
{
    unsigned control;

    if (!c)
        return 0;
    if (pa == 0x27u) {
        if (c->p27_tx.active != 1u)
            return 0;
        if (c->p27_tx.count < 15u)
            c->p27_tx.words[c->p27_tx.count++] = val;
        else
            c->p27_tx.overflow = 1u;
        return 0;
    }
    if (pa != 0x21u)
        return 0;

    control = val & 0x0e00u;
    if (control == 0x0a00u) {
        c->p27_tx.count = 0u;
        c->p27_tx.overflow = 0u;
        c->p27_tx.active = 1u;
        g_p27_tx_req_stage = c->rach_tx_script_stage;
        c->p27_tx_request_valid =
            (uint16_t)(c->rach_tx_script_stage == 4u);
        c->p27_tx_request_cycle = c->p27_tx_request_valid
                                ? c->rach_tx_script_start_cycle : 0u;
        c->rach_tx_script_start_cycle = 0u;
        c->rach_tx_script_stage = 0u;
        return 0;
    }
    if (control == 0x0600u) {
        int complete = c->p27_tx.active == 1u && !c->p27_tx.overflow &&
                       c->p27_tx.count == 15u;
        g_p27_tx_req_valid = c->p27_tx_request_valid;
        /* State 2 is a peripheral-owned completed TX buffer.  P21 commits
         * the payload here; the active P0F=09C4 compare releases it later. */
        c->p27_tx.active = complete ? 2u : 0u;
        c->p27_tx.count = 0u;
        c->p27_tx.overflow = 0u;
        if (!complete) {
            c->p27_tx_request_cycle = 0u;
            c->p27_tx_request_valid = 0u;
        }
        return complete ? 1 : -1;
    }

    /* Any other codec-control write inside the finite transaction aborts it;
     * a later commit can never reuse a partial payload. */
    if (c->p27_tx.active == 1u) {
        c->p27_tx.active = 0u;
        c->p27_tx.count = 0u;
        c->p27_tx.overflow = 0u;
        c->p27_tx_request_cycle = 0u;
        c->p27_tx_request_valid = 0u;
    }
    return 0;
}

void dsp54_rach_tx_p0f_observe(Dsp54BridgeCtx *c, uint16_t value,
                               uint64_t write_cycle)
{
    uint16_t arm_word;
    if (!c)
        return;
    /* The selected image owns the observed arm script. Unsupported or
     * unbound protocols cannot inherit either family's request timing. */
    if (ctsi_rom4_profile_selected(c))
        arm_word = 0x0612u;
    else if (ctsi_frame_counter_selected(c))
        arm_word = 0x0604u;
    else {
        c->rach_tx_script_start_cycle = 0u;
        c->rach_tx_script_stage = 0u;
        return;
    }
    if (value == 0x01F4u) {
        /* An open or committed buffer still owns its request edge. Once
         * released, the next external script is a new hardware transaction;
         * firmware/network retry policy must not throttle it here. */
        if (c->p27_tx.active != 0u)
            return;
        c->rach_tx_script_start_cycle = write_cycle;
        c->rach_tx_script_stage = 1u;
    } else if (value == 0x03E8u && c->rach_tx_script_stage == 1u) {
        c->rach_tx_script_stage = 2u;
    } else if (value == arm_word && c->rach_tx_script_stage == 2u) {
        c->rach_tx_script_stage = 3u;
    } else if (value == 0x09C4u && c->rach_tx_script_stage == 3u) {
        c->rach_tx_script_stage = 4u;
    } else {
        c->rach_tx_script_start_cycle = 0u;
        c->rach_tx_script_stage = 0u;
    }
}

int dsp54_p27_tx_release(Dsp54BridgeCtx *c, uint16_t active_p0f,
                         uint64_t *request_cycle)
{
    int request_valid;

    if (!c || c->p27_tx.active != 2u || active_p0f != 0x09C4u)
        return 0;
    request_valid = c->p27_tx_request_valid != 0u;
    if (request_cycle)
        *request_cycle = request_valid
                       ? c->p27_tx_request_cycle : 0u;
    c->p27_tx.active = 0u;
    c->p27_tx_request_cycle = 0u;
    c->p27_tx_request_valid = 0u;
    return request_valid ? 1 : -1;
}



// Dispatchable cmd bits of ISR 0x35B9 (first-match table 0x35C0-0x35F6): bit12, bits2-4,
// bits8-10, bit7, bit1, bit0, bits5-6. Bits 11/13-15 are NOT dispatched (status flags) —
// excluded from the level computation or an unacked bit15 would re-interrupt forever.
#define HOSTCMD_DISPATCH_MASK 0x17FFu

/* ROM4 checks both ring directions and uses a separate level comparator.
 * The caller rules out stores since the last full post-slice sample. */
bool dsp54_legacy_requests_quiet(const Dsp54BridgeCtx *bridge,
                                 const MdiCursorSnapshot *sample)
{
    if (!sample || !sample->valid || !bridge->mdi_post_seen ||
        sample->snd_tail != bridge->mdi_post_tail ||
        sample->snd_head != bridge->sem.ring_fiq_snd ||
        sample->rcv_tail != bridge->sem.ring_fiq_rcv ||
        bridge->cmdlevel_knob <= 0 || bridge->serving3800_held || bridge->terminal_held)
        return false;
    uint16_t requests = dsp54_cmdlevel_request_word(dsp54_bridge_requests_read_pa1(bridge),
                                                     sample->snd_tail, sample->snd_head);
    bool high = (requests & (uint16_t)~bridge->requests.mask & HOSTCMD_DISPATCH_MASK) != 0;
    return high == bridge->cmdlevel_state;
}

uint16_t mcu_word(DspMem mem, uint32_t a) {
    if (!a || !mem.base) return 0;
    uint32_t i = a & mem.mask;
    return (uint16_t)((mem.base[i] << 8) | mem.base[i + 1]);   // BE halfword (ARM core is BE)
}
void mcu_set_word(DspMem mem, uint32_t a, uint16_t v) {
    if (!a || !mem.base) return;
    uint32_t i = a & mem.mask;
    mem.base[i] = (uint8_t)(v >> 8); mem.base[i + 1] = (uint8_t)v;
}
/* Shared startup-address resolution. The parked admission seam may resolve
 * these same run-stable settings before the worker's first port_lazy call. */
static void port_mailbox_addresses(Dsp54BridgeCtx *bc)
{
    const char *p1 = getenv("DSP54_PORT1ADDR"); if (p1 && *p1) bc->sem.port1_addr = (uint32_t)strtoul(p1,0,0);
    const char *p2 = getenv("DSP54_PORT2ADDR"); if (p2 && *p2) bc->sem.port2_addr = (uint32_t)strtoul(p2,0,0);
    const char *w1 = getenv("DSP54_PORT1WADDR"); if (w1 && *w1) bc->sem.port1_waddr = (uint32_t)strtoul(w1,0,0);
    const char *w2 = getenv("DSP54_PORT2WADDR"); if (w2 && *w2) bc->sem.port2_waddr = (uint32_t)strtoul(w2,0,0);
}

int c54x_parallel_memory_safe(void *ctx)
{
    Dsp54BridgeCtx *bc = ctx;
    if (!bc || !bc->dsp)
        return 0;
    if (!bc->sem.port_init)
        port_mailbox_addresses(bc);
    return !bc->sem.port1_waddr && !bc->sem.port2_waddr;
}

void port_lazy(void) {
    if (g_port_init) return;
    g_port_init = 1;
    port_mailbox_addresses(g_bc);
    g_rflog = getenv("DSP54_RFLOG") ? 1 : 0;
    g_rfprodtrace = getenv("DSP54_RF_PRODUCER_TRACE") ? 1 : 0;
    g_fcchpairtrace = getenv("DSP54_FCCHPAIRTRACE") ? 1 : 0;
    rf_windowtrace_lazy();
    g_rf_nobcchalign = getenv("DSP54_RF_NOBCCHALIGN") ? 1 : 0;
}

// === DSP54_CMDLEVEL — the modeled level comparator on the DSP host-cmd INT2 line =========
// RE-grounded 2026-06-11. The C54x INT0-INT3 pins are EDGE-SAMPLED (SPRS039C: two-flip-flop
// synchronizer latches a falling edge into IFR), but the firmware's shared INT1/2/3 ISR
// (0x3598) is written against a LEVEL source: its exit (0x35F7) pulses port2=0xFFFF then
// restores — masking everything so the line deasserts and RE-EDGES if requests remain. That
// idiom only makes sense if MAD2 glue asserts the pin combinationally while
//     ((~port2) & port1) & dispatchable != 0
// i.e. "any unmasked modeled request pending". The ROM5/6 code tests an
// explicit experiment hypothesis: an MCU FIQ1 W1C strobe posts request bit 0x0002
// through the typed boundary. That reciprocal silicon coupling is not yet proven.
// Other families retain the UNFAITHFULL tail-change compatibility detector.
//
// Operational default: enabled under DSP54_COSIM unless DSP54_CMDLEVEL=0 opts out for A/B.
// Evaluation is run-mode only (`g_dsp_run`); no hardware-equivalence claim is implied.
// Unit 6: CMDLEVEL comparator state, the CTSI ownership-probe latches, the
// doorbell vector and the COMMLOG knob cache live in the per-Mad2 context.
// === DSP54_COMMLOG — unified bidirectional MCU<->DSP comms trace =========================
// One decoded, timestamped, PC-tagged line per signalling event so a run shows EXACTLY what
// the two cores send each other: reset/hold/release, the DSPINT (M->D) and HINT (D->M)
// doorbells, the MDISND (M->D) and MDIRCV (D->M) rings, and the mailbox/version handshake.
//   M->D events may carry MCU PC through the explicitly unlocked diagnostic seam.
//   D->M events carry the DSP PC sampled when the change is detected (±a few insns at RATIO>1).
// Default OFF; read-only. Decodes a window offset k (DSP 0x800+k <-> MCU 0x10000+2k).
// Evaluate the CMDLEVEL comparator and deliver one INT2 edge per 0->1 level transition.
// Called event-driven for DSP mask/ack writes and sampled per-tick as a backstop.
// Deassertions update state; only a modeled 0->1 level transition pulses INT2.
static void bit1_post_event_set(uint16_t tail);
/* The signature covers ROM5/6 requests and legacy inputs, including
 * holds, sampled line history, and bridge/DSP identity. A changed
 * input forces an evaluation and stores its settled signature.
 * Reset and restore invalidate the cache. Selected ROM4 instead uses
 * its own posted tail and INT2 comparator level. */
typedef struct CmdlevelSig {
    const void *bc;
    const void *dsp;
    uint32_t port1_addr;
    uint32_t port2_addr;
    uint16_t tail;
    uint16_t head;
    uint16_t p1;
    uint16_t p2;
    uint16_t pending;
    uint16_t mask;
    uint16_t dispatch;
    uint8_t selected;
    uint8_t mask_valid;
    uint8_t line_sample_valid;
    uint8_t line;
    uint8_t snapshot_present;
    int8_t cmdlevel_state;
    uint16_t sampled_pending;
    uint16_t sampled_mask;
    uint16_t sampled_dispatch;
    uint8_t sampled_mask_valid;
} CmdlevelSig;
static CmdlevelSig g_cmdlevel_sig;
static int g_cmdlevel_sig_valid;

static void cmdlevel_sig_compute(CmdlevelSig *sig)
{
    memset(sig, 0, sizeof *sig);
    sig->bc = g_bc;
    sig->dsp = g_dsp;
    sig->port1_addr = g_port1_addr;
    sig->port2_addr = g_port2_addr;
    sig->cmdlevel_state = (int8_t)g_cmdlevel_state;
    sig->selected = dsp54_bridge_requests_selected(g_bc) ? 1u : 0u;
    if (sig->selected) {
        sig->pending = g_bc->requests.pending;
        sig->mask = g_bc->requests.mask;
        sig->mask_valid = g_bc->requests.mask_valid;
        sig->line_sample_valid = g_bc->requests.line_sample_valid;
        sig->line = (uint8_t)g_bc->requests.line;
        sig->sampled_pending = g_bc->requests.sampled_pending;
        sig->sampled_mask = g_bc->requests.sampled_mask;
        sig->sampled_dispatch = g_bc->requests.sampled_dispatch;
        sig->sampled_mask_valid = g_bc->requests.sampled_mask_valid;
        sig->dispatch = HOSTCMD_DISPATCH_MASK;
        if (g_ctsi_serving3800_held || g_ctsi_terminal_service_held)
            sig->dispatch = (uint16_t)(sig->dispatch & (uint16_t)~0x0008u);
    } else {
        const MdiCursorSnapshot *sample = dsp54_ring_snapshot_current();
        sig->snapshot_present = sample != NULL;
        if (sample) {
            sig->tail = sample->snd_tail;
            sig->head = sample->snd_head;
        } else {
            sig->tail = dsp54_hpi_read(g_dsp, 0x000100A4u);
            sig->head = dsp54_hpi_read(g_dsp, 0x000100A6u);
        }
        sig->p1 = dsp54_bridge_request_ports_independent(g_bc)
            ? dsp54_bridge_requests_read_pa1(g_bc)
            : dsp54_hpi_read(g_dsp, g_port1_addr);
        sig->p2 = dsp54_bridge_request_ports_independent(g_bc)
            ? g_bc->requests.mask : dsp54_hpi_read(g_dsp, g_port2_addr);
        sig->dispatch = (uint16_t)(
            (g_ctsi_serving3800_held ? 1u : 0u) |
            (g_ctsi_terminal_service_held ? 2u : 0u));
    }
}

/* Snapshot restore and bridge reset replace the comparator's sampled
 * history wholesale; no signature may survive them. */
void dsp54_cmdlevel_cache_invalidate(void)
{
    g_cmdlevel_typed_dirty = 1;
    g_cmdlevel_sig_valid = 0;
}

static int cmdlevel_typed_inputs_settled(void)
{
    const CmdlevelSig *sig = &g_cmdlevel_sig;
    if (g_cmdlevel_typed_dirty || !g_cmdlevel_sig_valid || !sig->selected)
        return 0;
    const Dsp54BridgeCtx *bc = g_bc;
    if (sig->bc != bc || !dsp54_bridge_requests_selected(bc) ||
        sig->dsp != bc->dsp || !bc->requests.line_sample_valid ||
        sig->port1_addr != bc->sem.port1_addr || sig->port2_addr != bc->sem.port2_addr ||
        sig->cmdlevel_state != (int8_t)bc->cmdlevel_state)
        return 0;
    uint16_t dispatch = HOSTCMD_DISPATCH_MASK;
    if (bc->serving3800_held || bc->terminal_held)
        dispatch &= (uint16_t)~0x0008u;
    return dispatch == sig->dispatch;
}


static void cmdlevel_eval_run(uint64_t dsp_steps);
void cmdlevel_eval(uint64_t dsp_steps) {
    if (g_cmdlevel < 0) g_cmdlevel = dsp54_faithful("DSP54_CMDLEVEL");
    if (!g_cmdlevel || !g_dsp || !g_dsp_run) return;
    port_lazy();
    /* ROM4 already remembers the posted tail and the comparator level.
     * Resampling either can only act on a change, so evaluating the
     * comparator directly is cheaper than building a second snapshot. */
    if (g_bc->selected_image_protocol_valid &&
        g_bc->selected_image_protocol == DSP54_RF_PROTOCOL_ROM4) {
        g_bc->cmdlevel_sample_current = false;
        cmdlevel_eval_run(dsp_steps);
        return;
    }
    if (cmdlevel_typed_inputs_settled()) {
        return;
    }
    {
        CmdlevelSig sig;
        cmdlevel_sig_compute(&sig);
        if (g_cmdlevel_sig_valid &&
            !memcmp(&sig, &g_cmdlevel_sig, sizeof sig)) {
            g_bc->cmdlevel_sample_current = sig.selected && sig.line_sample_valid;
            g_cmdlevel_typed_dirty = 0;
            return;
        }
    }
    cmdlevel_eval_run(dsp_steps);
    /* Store the SETTLED signature: the evaluation moves the comparator
     * state and the sampler history, so the next hit must compare
     * against what this run left behind, not what it entered with. */
    cmdlevel_sig_compute(&g_cmdlevel_sig);
    g_cmdlevel_sig_valid = 1;
    g_cmdlevel_typed_dirty = 0;
}

static void cmdlevel_eval_run(uint64_t dsp_steps) {
    if (dsp54_bridge_requests_selected(g_bc)) {
        Dsp54BridgeRequestEdge edge;
        uint16_t dispatch = HOSTCMD_DISPATCH_MASK;
        /* Existing compare ownership suppresses this source until release;
         * unrelated sources and their line history remain independent. */
        if (g_ctsi_serving3800_held || g_ctsi_terminal_service_held)
            dispatch &= (uint16_t)~0x0008u;
        /* Requests come from peripheral sources. Ring cursors and API
         * payload do not assert this line or get rewritten by sampling. */
        if (dsp54_bridge_requests_state_sample_line(&g_bc->requests, dispatch,
                                                   &edge) != DSP54_BRIDGE_REQUESTS_OK)
            return;
        if (edge != DSP54_REQUEST_EDGE_NONE) {
            g_cmdlevel_edges++;
            /* ROM5/6 PA1/PA2 peripheral requests assert INT1. The counter
             * comparator positive/nonmatch bench controls pin vector17. */
            dsp54_host_interrupt_evidence(g_dsp, 17, edge);
        }
        /* This compatibility scalar is not the ROM6 line-history owner. */
        g_cmdlevel_state = g_bc->requests.line == DSP54_REQUEST_LINE_HIGH;
        g_bc->cmdlevel_sample_current = true;
        return;
    }
    uint16_t tail, head;
    {
        const MdiCursorSnapshot *sample = dsp54_ring_snapshot_current();
        if (sample) {
            tail = sample->snd_tail;
            head = sample->snd_head;
        } else {
            tail = dsp54_hpi_read(g_dsp, 0x000100A4u);   // MDISND tail (MCU advances)
            head = dsp54_hpi_read(g_dsp, 0x000100A6u);   // MDISND head (DSP advances)
        }
    }
    /* Legacy ROM4 compatibility still infers its bit1 event from the
     * MCU-published tail. This detector is UNFAITHFULL as a physical
     * notification model; ROM5/6 use the separate FIQ1 strobe
     * hypothesis and never derives requests from ring cursors. */
    if (!dsp54_bridge_requests_selected(g_bc))
        bit1_post_event_set(tail);
    uint16_t p1;
    uint16_t p2;
    int level;
    p1 = dsp54_bridge_request_ports_independent(g_bc)
        ? dsp54_bridge_requests_read_pa1(g_bc)
        : dsp54_hpi_read(g_dsp, g_port1_addr);
    p2 = dsp54_bridge_request_ports_independent(g_bc)
        ? g_bc->requests.mask : dsp54_hpi_read(g_dsp, g_port2_addr);
    p1 = dsp54_cmdlevel_request_word(p1, tail, head);
    level = (((uint16_t)~p2 & p1) & HOSTCMD_DISPATCH_MASK) != 0;
    /* ROM4 keeps the legacy post-event/INT2 policy. The peripheral latch is
     * separate from API854/855, which firmware uses for COBBA parameters. */
    /* The 3800 ownership discriminator keeps the physical request latch
     * asserted while the synchronous 0x9AA8 receive callback owns the DSP.
     * Preserve unrelated host-command edges, but do not let bit 3 turn the
     * comparator match into an INT2/vector service until the release hook
     * observes the callback's 0x9D37 limit restoration. */
    if ((g_ctsi_serving3800_held || g_ctsi_terminal_service_held) &&
        (p1 & 0x0008u) && !(p2 & 0x0008u)) {
        uint16_t p1_other = (uint16_t)(p1 & ~0x0008u);
        int other_level = (((uint16_t)~p2 & p1_other) &
                           HOSTCMD_DISPATCH_MASK) != 0;
        if (other_level && !g_cmdlevel_state) {
            g_cmdlevel_edges++;
            dsp54_host_interrupt(g_dsp, 18);
            if ((g_log || dsp54_diag_commlog_level() > 0) && g_cmdlevel_edges <= 32)
                fprintf(stderr,
                        "[dsp54] CMDLEVEL held-compare unrelated edge#%llu "
                        "p1=0x%04X p2=0x%04X @dsp_steps=%lluk\n",
                        g_cmdlevel_edges, p1, p2,
                        (unsigned long long)(dsp_steps / 1000));
        }
        g_cmdlevel_state = other_level;
        return;
    }
    if (level && !g_cmdlevel_state) {
        g_cmdlevel_edges++;
        dsp54_host_interrupt(g_dsp, 18);                  // INT2 -> vec18 -> 0x3598
        if ((g_log || dsp54_diag_commlog_level() > 0) && g_cmdlevel_edges <= 32)
            fprintf(stderr, "[dsp54] CMDLEVEL edge#%llu INT2 p1=0x%04X p2=0x%04X tail=0x%02X "
                    "head=0x%02X @dsp_steps=%lluk\n", g_cmdlevel_edges, p1, p2, tail, head,
                    (unsigned long long)(dsp_steps/1000));

    }
    g_cmdlevel_state = level;
}

/* Legacy mailbox-tail notification baseline.
 * Repeated posts coalesce until the DSP acknowledges the request. */
static void bit1_post_event_set(uint16_t tail)
{
    Dsp54BridgeCtx *bridge = g_bc;
    if (!bridge->mdi_post_seen) {
        bridge->mdi_post_tail = tail;
        bridge->mdi_post_seen = 1u;
        return;
    }
    if (tail == bridge->mdi_post_tail)
        return;
    bridge->mdi_post_tail = tail;
    if (dsp54_bridge_request_ports_independent(bridge)) {
        Dsp54MachineStamp now = { bridge->tick_svc.clock.rtc_mono,
                                 bridge->tick_svc.clock.dsp_steps };
        (void)dsp54_bridge_requests_assert(bridge, now, 0x0002u);
    } else {
        uint16_t req = dsp54_hpi_read(g_dsp, g_port1_addr);
        if (!(req & 0x0002u))
            dsp54_hpi_write(g_dsp, g_port1_addr, (uint16_t)(req | 0x0002u));
    }
    /* cmdlevel_eval samples the cause word and delivers the edge. */
}

// === DSP54_SLOTTIMER — the CTSI frame/slot timer behind host-cmd request bit3 ============
// The ROM-visible part of the CTSI contract is now bounded, but the silicon meaning of a
// port-0x0F write is intentionally *not* promoted here.  Static MAD2 evidence establishes
// that the frame/event machinery is gated by [0x195C] bit1 (the frame-wait primitive 0x407C
// sleeps at 0x408C), and that the host-command request-bit3 handler (resident 0x364A-0x367C,
// overlay copy 0x25CE-0x25FA) services the port-0x0F expiry through INT2.  It also establishes
// port 0x0E as the 4999/5000-quarter-symbol frame-period surface and port 0x10 as a live
// readback.  The event-script words written to port 0x0F (including 500..4210 and 15000)
// could still be relative reloads, absolute compare targets, or banked event values; the ROM
// has no port-0x0F readback that disambiguates them.  The bridge therefore retains a relative
// one-shot as its historical default approximation, but this comment must not be read as a
// hardware-contract claim.  A production change requires source/peripheral evidence and the
// immutable-BTS 0x0050 four-burst acceptance gate.
//   Without this timer the cosim gets exactly TWO frame events per boot — the MCU's
// initially-latched port1 bit3 serviced twice, then ack-cleared forever (pmap: two 0x25DA
// reloads, then ports 0x38-0x3C never touched, no d2m GSM reports — the handoff's finding).
// Faithful default under DSP54_COSIM (DSP54_SLOTTIMER=0 opts out for A/B).
// DSP54_SLOTTIMER_SCALE overrides host cycles per quarter-symbol tick (default 12: the
// host clock models the 13MHz ARM cycle domain).
/* Last port-0x0E write.  The historical bridge uses it as an INT0 period, but
 * the ROM's 0x58CC caller also programs it as part of channel timing; do not
 * promote the frame-length interpretation until the port-0x0E ledger closes. */
void slottimer_lazy(void) {
    if (g_slottimer >= 0) return;
    g_slottimer = dsp54_faithful("DSP54_SLOTTIMER");
    const char *s = getenv("DSP54_SLOTTIMER_SCALE");
    if (s && *s) { long v = strtol(s, 0, 0); if (v > 0) g_slottimer_scale = v; }
}

// === Fake COBBA-GJ codec/RF-interface serial register file ==============================
// COBBA is the baseband↔RF + audio analog ASIC (service manual): A/D-D/A of the I/Q RX/TX
// paths, the analog TXC/AFC to RF + AGC from RF, AND the audio codec (mic/ear, keypad-tone/
// DTMF decode). MAD↔COBBA = a PARALLEL link (high-speed RF signalling) + a SERIAL link (PCM
// audio). The DSP serial link is bit-banged over I/O ports 0x2C (write = 0x10|reg select) and
// 0x2D (read = bit12 ready/busy + 12-bit data); primitive 0x465C, reader 0x4610 (sign-extends
// via 0x4650). **The cmd-0x70 self-test reads COBBA regs 5 & 6 as 12-bit ADC values**
// (0x4AEA/0x4AF5) — analog measurements (AGC/AFC/reference) — and the MCU validator range-
// checks them. With no RF those read a nominal reference; a faithful COBBA returning in-band
// values makes the self-test PASS organically (the real CONTACT SERVICE fix: model the
// measurement INPUT, never patch the report OUTPUT). Register-level model: latch addr from 0x2C,
// return the reg file on 0x2D with bit12=0 (ready, so the bring-up spin at 0x45F8 exits).

uint16_t c54x_rf_channel(CobbaRfState *rf)
{
    if (!rf)
        return 0;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    return cobba_rf_receiver_channel(&cobba_owner);
}

#ifdef DSP54_TEST_HOOKS
static int c54x_rf_synth_pair_channel(uint16_t lo, uint16_t hi,
                                      uint16_t *channel)
{
    uint32_t packed;
    uint32_t divider;

    if (!channel || hi != 0x0030u)
        return 0;
    /* NSE-1 v5.30's externally visible dual-modulus format is produced by
     * resident PROM 0x402E: (N >> 6) occupies bits 19:7, N & 63 occupies
     * bits 5:0, and the high word carries tag 0x0030.  The RF-module profile
     * offset is 0x13A6 (5030), so the observed 0030:2727 pair is ARFCN 1 and
     * the cold SEARCH_LIST sweep advances one channel per pair. */
    packed = ((uint32_t)(hi & 0x000fu) << 16) | lo;
    divider = ((packed >> 7) << 6) | (packed & 0x003fu);
    if (divider < 0x13A6u || divider - 0x13A6u > 1023u)
        return 0;
    *channel = (uint16_t)(divider - 0x13A6u);
    return 1;
}
#endif /* DSP54_TEST_HOOKS: helper is test-seam-only. */

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_synth_pair_channel(uint16_t lo, uint16_t hi,
                                          uint16_t *channel)
{
    return c54x_rf_synth_pair_channel(lo, hi, channel);
}
#endif

/* DSP54_PORTLEDGER_PC=1 (tones-hunt attribution diag): append a PORTLEDGER-PC
 * line with exact PORTW PC when available and private status fields when the
 * observation guard permits them. Legacy callbacks and reads use a guarded
 * PC sample or an explicit unavailable marker. Default OFF; bounded by the
 * same host window + quota as PORTLEDGER itself. */
static int portledger_pc_on(void)
{
    static int v = -1;
    if (v < 0) v = getenv("DSP54_PORTLEDGER_PC") ? 1 : 0;
    return v;
}

/* PORTLEDGER runs before port-specific hot_env_lazy() calls in the write
 * dispatcher. Keep its range/quota cache independent so the first port event
 * is visible without initializing RF policy. */
void dsp54_portledger_env_lazy(void)
{
    const char *host;
    uint64_t lo, hi;

    if (g_hot_env.portledger_config_init)
        return;
    g_hot_env.portledger_config_init = 1;
    g_hot_env.portledger_on = 0;
    g_hot_env.portledger_lo = 0u;
    g_hot_env.portledger_hi = 0u;
    g_hot_env.portledger_left = 65536u;
    host = getenv("DSP54_PORTLEDGER_HOST");
    if (dsp54_trace_range_parse_u64_pair(host, &lo, &hi)) {
        g_hot_env.portledger_lo = lo;
        g_hot_env.portledger_hi = hi;
        g_hot_env.portledger_on = 1;
    }
}

void portledger_emit(Dsp54MachineStamp now, uint16_t pa, char dir,
                     uint16_t val, int writer_pc_available,
                     uint16_t writer_pc)
{
    Dsp54RfEdgePcStatus pc_status;
    uint16_t sampled_pc = 0u;
    char pc_value[48];
    const char *pc_source;

    dsp54_portledger_env_lazy();
    if (!g_hot_env.portledger_on || !g_hot_env.portledger_left)
        return;
    /* DSP54_PORTLEDGER_PORTS=31,32 (tones-hunt): narrow the ledger to the listed
     * ports (hex, comma-separated) so a full-run window stays within quota.
     * Default (unset): the legacy 10-port set below. */
    { static int pf_init = 0; static uint32_t pf_mask[8];
      static int pf_narrow = 0;
      if (!pf_init) { pf_init = 1; const char *p = getenv("DSP54_PORTLEDGER_PORTS");
          if (p && *p) { char buf[128]; snprintf(buf, sizeof buf, "%s", p);
              for (char *t = strtok(buf, ","); t; t = strtok(0, ",")) {
                  unsigned v = (unsigned)strtoul(t, 0, 16);
                  if (v < 256u) { pf_mask[v >> 5] |= 1u << (v & 31u); pf_narrow = 1; } } } }
      if (pf_narrow) { if (pa >= 256u || !(pf_mask[pa >> 5] & (1u << (pa & 31u)))) return; }
      else if (pa != 0x03u && pa != 0x04u && pa != 0x0Cu &&
        pa != 0x0Du && pa != 0x0Eu && pa != 0x0Fu &&
        pa != 0x10u && pa != 0x29u && pa != 0x31u && pa != 0x32u)
        return; }
    if (dir != 'R' && dir != 'W')
        return;
    if (g_host_cycle < g_hot_env.portledger_lo ||
        g_host_cycle > g_hot_env.portledger_hi)
        return;

    pc_status = dsp54_rf_edge_private_pc_status(g_dsp != NULL, &sampled_pc);
    if (writer_pc_available) {
        snprintf(pc_value, sizeof pc_value, "%04x", writer_pc);
        pc_source = "portw";
    } else if (pc_status == DSP54_RF_EDGE_PC_AVAILABLE) {
        snprintf(pc_value, sizeof pc_value, "%04x", sampled_pc);
        pc_source = "private";
    } else if (pc_status == DSP54_RF_EDGE_PC_CORE_UNAVAILABLE) {
        snprintf(pc_value, sizeof pc_value,
                 "unavailable(core-not-initialized)");
        pc_source = "private";
    } else {
        snprintf(pc_value, sizeof pc_value,
                 "unavailable(private-observation-disabled)");
        pc_source = "private";
    }

    --g_hot_env.portledger_left;
    dsp54_ports_trace_portledger(dir, pa, val, g_host_cycle,
                                 now.mono_cycles, now.dsp_steps, g_bc != 0,
                                 g_bc ? g_bc->slottimer_deadline : 0,
                                 g_bc ? g_bc->frame_tick_next : 0,
                                 g_bc ? g_bc->frame_tick_last_mode : 0,
                                 g_bc ? g_bc->free_frame_valid : 0,
                                 g_bc ? g_bc->free_frame_next : 0,
                                 g_bc ? g_bc->free_frame_generation : 0,
                                 pc_value, pc_source);
    if (portledger_pc_on() && (writer_pc_available || g_dsp)) {
        Dsp54Status st;
        char sp[16] = "unavailable";
        char st1[16] = "unavailable";
        char ifr[16] = "unavailable";
        char imr[16] = "unavailable";
        char pmst[16] = "unavailable";
        char idle[16] = "unavailable";
        char insn[16] = "unavailable";

        if (pc_status == DSP54_RF_EDGE_PC_AVAILABLE && g_dsp) {
            /* Keep private DSP status fields behind the existing observation
             * gate; the writer PC is available independently. */
            dsp54_diag_status(g_dsp, &st);
            snprintf(sp, sizeof sp, "%04x", st.sp);
            snprintf(st1, sizeof st1, "%04x", st.st1);
            snprintf(ifr, sizeof ifr, "%04x/known:%04x", st.ifr, st.ifr_known);
            snprintf(imr, sizeof imr, "%04x", st.imr);
            snprintf(pmst, sizeof pmst, "%04x", st.pmst);
            snprintf(idle, sizeof idle, "%d", st.idle);
            snprintf(insn, sizeof insn, "%u", dsp54_insn_count(g_dsp));
        }
        fprintf(stderr,
                "[dsp54] PORTLEDGER-PC dir=%c pa=%02x val=%04x host=%llu dsp=%llu "
                "pc=%s pc_source=%s sp=%s st1=%s ifr=%s imr=%s pmst=%s "
                "idle=%s insn=%s\n",
                dir, pa, val,
                (unsigned long long)g_host_cycle,
                (unsigned long long)now.dsp_steps,
                pc_value, writer_pc_available ? "portw" : "private",
                sp, st1, ifr, imr, pmst, idle, insn);
    }
}


uint16_t c54x_port_read(void *opaque, uint16_t pa) {
    if (pa >= 0x0100u)
        return 0;
    /* The port token may be the bridge or a caller-owned monitor binding. */
    CobbaRfSampleObserverContext *rf_observer = NULL;
    CobbaRfSampleObserverContext *join_observer = NULL;
    Dsp54BridgeCtx *bc = dsp54_rf_monitor_bridge_from_opaque(opaque, &rf_observer);
    /* Native boot_trace has no GUI RF monitor binding.  The active bridge is
     * still the authoritative owner for the passive join; recover it only
     * for the explicit private-observation path, leaving default dispatch
     * and all monitor routing unchanged. */
    if (!bc && dsp54_diag_private_observation_enabled() &&
        dsp54_rf_signal_join_trace_enabled())
        bc = dsp54_bridge_active_ctx();
    DspClock svc_clk = bc ? bc->tick_svc.clock : (DspClock){ 0u, 0u };
    DspMem svc_mem = bc ? bc->tick_svc.mem : (DspMem){ NULL, 0u };
    CobbaRfState *svc_rf = bc ? bc->tick_svc.radio.rf : NULL;
    Dsp54MachineStamp now = { svc_clk.rtc_mono, svc_clk.dsp_steps };
    CobbaRfFcchTraceCoordinate fcch_trace_coordinate = {
        .host_cycle = g_host_cycle,
        .mono_cycles = now.mono_cycles,
        .dsp_steps = now.dsp_steps,
        .air_qs = 0u,
    };
    if (bc && bc->dsp && svc_rf &&
        dsp54_diag_private_observation_enabled() &&
        dsp54_rf_signal_join_trace_enabled())
        join_observer = dsp54_rf_signal_join_observer(
            bc, bc->dsp, svc_rf,
            bc->rf_frame_counter.counter.epoch_generation);
    /* pa4 measurement-engine: a due completion (strobe + ROM dwell) lands
     * ahead of this read, so the firmware's next gate check observes it. */
    cobba_meas_engine_drain(bc, (uint32_t)dsp54_elapsed_cycles(bc ? bc->dsp : NULL));
    port_lazy();
    if (!g_p27_init) { g_p27_init = 1;
        const char *v = getenv("DSP54_P27"); if (v && *v) { g_p27_on = 1; g_p27_val = (uint16_t)strtol(v, 0, 0); } }
    uint16_t rv = 0;
    // Fake COBBA codec input: while DSP54_COBBA is on, the codec serial handshake (port 0x2D)
    // reports READY (bit12) and the ADC/sample ports (0x21 read, 0x27 FIFO) return the COBBA
    // input — silence (0) by default, DSP54_COBBA_IN=<hex> to inject a constant test sample
    // (e.g. a mic level). PA21 writes in this I/O-port path are control/flush
    // traffic; the PCM DAC stream is the held McBSP DXR word sampled by the
    // fixed-rate frame boundary in c54x_tick().
    static int cob = -1, cob_in_init = 0; static uint16_t cob_in = 0;
    if (cob < 0) cob = dsp54_faithful("DSP54_COBBA");
    if (cob && !cob_in_init) { cob_in_init = 1; const char *v = getenv("DSP54_COBBA_IN");
        if (v && *v) cob_in = (uint16_t)strtol(v, 0, 0); }
    /* P10 samples ROM6's coarse rollover counter; older profiles retain
     * their existing readback. Reading never loads or rephases either. */
    if (pa == 0x10) {
        hot_env_lazy();
        rv = ctsi_port10_return_value(now);
        if (g_hot_env.ctsi_counter_block &&
            g_ctsi_counter_block.valid && bc) {
            /* The ROM's 0x9934 read is followed by the 0x994F p0F write only
             * a few host cycles later.  Latch the integer CTSI sample that
             * crossed the DSP port, rather than allowing a sub-tick host
             * advance between the read and compare programming to change the
             * compare base.  The same bus-visible latch distinguishes a
             * P10 -> P0E reload commit from unrelated P0E writes.  Each
             * consumer still applies it only inside one hardware tick. */
            g_ctsi_port10_latch_valid = 1;
            g_ctsi_port10_latched_value = rv;
            g_ctsi_port10_latched_rtc = svc_clk.rtc_mono;
        }
        if (g_hot_env.ctsi_port10_trace && g_ctsi_port10_trace_n < 128u &&
            ctsi_trace_window_matches()) {
            Dsp54Status st;
            uint16_t mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
            uint16_t desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
            uint16_t idx = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FEu) : 0u;
            uint16_t limit = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FFu) : 0u;
            uint16_t local_fn = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x0913u) : 0u;
            uint16_t local_t3 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x0915u) : 0u;
            uint16_t phase = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x193Du) : 0u;
            uint16_t saved = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1977u) : 0u;
            uint16_t sched_time = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1933u) : 0u;
            uint16_t callback_state = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Eu) : 0u;
            if (g_dsp)
                dsp54_diag_status(g_dsp, &st);
            fprintf(stderr,
                    "[dsp54] CTSI-PORT10-RD #%u rtc=%llu host=%llu dsp=%llu "
                    "pc=%04x rv=%04x model=%d mode=%04x desc=%04x "
                    "local=%04x/t3=%04x phase=%04x idx=%04x limit=%04x "
                    "saved=%04x sched=%04x cb=%04x "
                    "slottimer=%d deadline=%llu qs=%u framelen=%u\n",
                    ++g_ctsi_port10_trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    g_dsp ? st.pc : 0u, rv, g_hot_env.ctsi_port10_model,
                    mode, desc, local_fn, local_t3,
                    phase, idx, limit, saved, sched_time, callback_state,
                    g_slottimer,
                    (unsigned long long)g_slottimer_deadline,
                    (unsigned)g_slottimer_qs, (unsigned)g_slottimer_framelen);
        }
    }
    /* ROM5/6 read the hardware programming latch, including the phase-wrap
     * period. Other profiles and explicit diagnostics keep their own rules. */
    if (pa == 0x0Eu) {
        hot_env_lazy();
        rv = ctsi_port0e_return_value(now);
    }
    if (pa == 0x0Eu && g_dsp && g_hot_env.ctsi_port0e_trace &&
        g_ctsi_port0e_read_trace_n < 256u && ctsi_trace_window_matches()) {
        Dsp54Status st;
        CobbaRfContractState rf;
        uint16_t mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
        uint16_t desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
        uint16_t idx = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FEu) : 0u;
        uint16_t limit = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FFu) : 0u;
        uint16_t state = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x195Bu) : 0u;
        uint16_t raw_p10 = (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu);
        uint16_t corr06d7 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06D7u) : 0u;
        uint16_t sample06e9 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06E9u) : 0u;
        uint16_t saved1977 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1977u) : 0u;
        uint16_t timing17ad = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x17ADu) : 0u;
        uint16_t sched1933 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1933u) : 0u;
        uint16_t event091f = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x091Fu) : 0u;
        memset(&st, 0, sizeof st);
        if (g_dsp)
            dsp54_diag_status(g_dsp, &st);
        dsp54_diag_rf_contract_state(&rf);
        fprintf(stderr,
                "[dsp54] CTSI-PORT0E-RD #%u rtc=%llu host=%llu dsp=%llu "
                "pc=%04x rv=%04x model=%d current10=%04x last_write=%04x "
                "corr06d7=%04x sample06e9=%04x saved1977=%04x "
                "op0217ad=%04x sched1933=%04x event091f=%04x "
                "mode=%04x desc=%04x idx=%04x limit=%04x state=%04x "
                "local=%04x/%04x/%04x/%04x p0f_gen=%llu p0f_deadline=%llu "
                "raw_p10=%04x epoch_gen=%llu air=%u/%u/%c ifr=%04x imr=%04x st_ifr_known=%04x\n",
                ++g_ctsi_port0e_read_trace_n,
                (unsigned long long)svc_clk.rtc_mono,
                (unsigned long long)g_host_cycle,
                (unsigned long long)svc_clk.dsp_steps,
                g_dsp ? st.pc : 0u, rv, g_hot_env.ctsi_port0e_model,
                raw_p10, g_ctsi_port0e_last_write,
                corr06d7, sample06e9, saved1977, timing17ad,
                sched1933, event091f,
                mode, desc, idx, limit, state,
                dsp54_diag_data_peek(g_dsp, 0x0913u),
                dsp54_diag_data_peek(g_dsp, 0x0914u),
                dsp54_diag_data_peek(g_dsp, 0x0915u),
                dsp54_diag_data_peek(g_dsp, 0x0916u),
                (unsigned long long)g_ctsi_port0f_generation,
                (unsigned long long)g_slottimer_deadline,
                raw_p10, (unsigned long long)g_ctsi_trace_epoch_generation,
                rf.frame, rf.pos, rf.burst ? rf.burst : '-', st.ifr, st.imr, st.ifr_known);
    }
    if (pa == 0x2D) {
        if (cob) { cobba_lazy();                                // COBBA serial: bit12=0 (ready) + reg value
            // bit12 always reads 0 (instant ready) so the 0x465C/0x466F/0x45F8 busy-polls exit;
            // the low 12 bits are the addressed register's value (the 12-bit ADC reading).
            rv = cobba_serial_read_value(&g_cobba);
            if (g_cobbalog)
                fprintf(stderr, "[cobba] R reg[0x%02X] -> 0x%03X  dsp_pc=0x%04X\n",
                        g_cobba.addr & (COBBA_NREG - 1u), rv, dsp54_diag_pc());
        }
    }
    else if (pa == 0x27) {                                                  // codec RX FIFO
        /* The borrowed pointers track live RF state through the FIFO read. */
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(svc_rf);
        /* UNFAITHFULL input oracle: validate before consuming a word;
         * mismatch terminates without a pop or physical fallback. */
        dsp54_descriptor_oracle_guard_p27(bc, bc ? bc->dsp : NULL,
                                          &cobba_owner, svc_clk.rtc_mono);
        const bool diagnostic_window =
            cobba_rf_diagnostic_window_pending(&cobba_owner);
        const bool rf_enabled = !diagnostic_window && svc_rf &&
            cobba_rf_enabled(&cobba_owner);
        if (diagnostic_window) {
            /* UNFAITHFULL: explicit admitted input bypasses receiver gates and capture
             * setup. Consume the existing FIFO through the real P27 path;
             * no guest-private channel/mode cell selects these words. */
            CobbaRfSampleResult sample = cobba_rf_sample_result_at(
                &cobba_owner, 0xFFFFu,
                (rf_observer && rf_observer->observer) ? rf_observer : NULL,
                &fcch_trace_coordinate);
            rv = sample.value;
            p27_source_trace_with_observer(now, &sample, join_observer);
        }
        else if (rf_enabled &&
                 dsp54_bridge_pa09_probe_phase_capture_pending(bc) &&
                 cobba_owner.handset && cobba_owner.handset->rx_enabled) {
            /* A future signal-derived PA09 opportunity owns the receive
             * boundary until its autonomous physical block is emitted.  Do
             * not expose an early direct sample or synthesize P27 input. */
            rv = 0u;
        }
        else if (rf_enabled &&
                 dsp54_bridge_pa09_probe_phase_deferred(bc) &&
                 cobba_owner.handset && cobba_owner.handset->rx_enabled &&
                 cobba_owner.handset->fifo_count == 0u &&
                 !cobba_owner.handset->fifo_clocked) {
            /* A deferred PA09 compare owns this pre-clock read boundary. Do
             * not let the legacy direct generator advance or synthesize a
             * sample before the validated physical target; ordinary FIFO and
             * post-clock underrun behavior remains unchanged. */
            rv = 0u;
        }
        else if (rf_enabled) {                                           // RF/COBBA RX stream
            CobbaRfCaptureSetupState readout_setup;
            const CobbaRfCaptureSetupState *readout_setup_p = NULL;
            unsigned setup_activated = 0u;
            unsigned setup_discarded = 0u;
            /* Ordinary live/quiet FIFO reads do not inspect capture setup.
             * Keep the full snapshot off this billion-instruction path; the
             * one-shot marker is the only production condition that can make
             * the setup state relevant. */
            if (cobba_rf_latched_capture_setup_pending(&cobba_owner)) {
                cobba_rf_capture_setup_state(&cobba_owner, &readout_setup);
                readout_setup_p = &readout_setup;
            }
            // A FIFO read only consumes the already-clocked COBBA capture.  It
            // must never mutate the serving-cell identity; that snapshot is
            // installed once after mad2_sim_select_plmn(), just as ROM6
            // constructs its SI/LAI from the active SIM configuration.
            if (!g_rf_capture_readout_armed && g_rxstream_on &&
                readout_setup_p && readout_setup.setup_pending &&
                cobba_rf_latched_capture_available(&cobba_owner)) {
                rf_capture_lifecycle_emit(now, svc_rf, "p27-capture-read",
                                           "first-finite-read");
                /* Completion of the external P04/P29 envelope arms its
                 * transfer; the first subsequent P27 read selects the finite
                 * image. No resident mode/descriptor cell participates. */
                unsigned capture_offset =
                    !readout_setup.token_assignment_generation &&
                    g_hot_env.rf_capture_p03_setup_image ? 0u : 32u;
                cobba_rf_fifo_flush_capture(&cobba_owner);

                g_rf_capture_readout_armed =
                    cobba_rf_activate_latched_capture_offset(&cobba_owner, capture_offset);
                setup_activated = g_rf_capture_readout_armed ? 1u : 0u;
                if (g_rf_captrace_on && g_rf_capture_readout_armed) {
                    static uint32_t last_readout_epoch = UINT32_MAX;
                    static unsigned last_readout_idx;
                    unsigned ri = ++last_readout_idx;
                    uint32_t re = cobba_rf_capture_epoch(&cobba_owner);
                    fprintf(stderr,
                        "[dsp54] CAPTRACE-DIAG host=%llu dsp=%llu "
                        "mode=%04x desc=%04x "
                        "fn=%u bt32=%c bt56=%c "
                        "w32=%04x w56=%04x w88=%04x "
                        "rd#%u epoch=%u fcch=%u sync=%04x%s\n",
                        (unsigned long long)g_host_cycle,
                        (unsigned long long)svc_clk.dsp_steps,
                        dsp54_diag_data_peek(g_dsp, 0x00ACu),
                        dsp54_diag_data_peek(g_dsp, 0x194Cu),
                        (unsigned)cobba_rf_capture_peek_fn(&cobba_owner, 32u),
                        cobba_rf_capture_peek_burst(&cobba_owner, 32u),
                        cobba_rf_capture_peek_burst(&cobba_owner, 56u),
                        cobba_rf_capture_peek_word(&cobba_owner, 32u),
                        cobba_rf_capture_peek_word(&cobba_owner, 56u),
                        cobba_rf_capture_peek_word(&cobba_owner, 88u),
                        ri, re,
                        (unsigned)dsp54_diag_data_peek(g_dsp, 0x1344u),
                        (unsigned)dsp54_diag_data_peek(g_dsp, 0x1949u),
                        (last_readout_epoch != UINT32_MAX &&
                         re != last_readout_epoch)
                            ? " REFILL-MID-READOUT"
                            : "");
                    last_readout_epoch = re;
                }
                if (g_rf_capture_readout_armed &&
                    g_hot_env.rf_capture_setup32 &&
                    readout_setup_p &&
                    readout_setup_p->token_assignment_generation &&
                    cobba_rf_latched_capture_setup_discard(&cobba_owner, 32u)) {
                    setup_discarded = 1u;
                    /* Setup is consumed; arm at the first assigned image word. */
                    cobba_rf_ua_vectortrace_arm(&cobba_owner);
                    if (g_hot_env.rf_capture_setup32_trace &&
                        (!bc || svc_clk.dsp_steps >=
                                   g_hot_env.rf_capture_setup32_trace_after))
                        fprintf(stderr,
                            "[dsp54] RF-CAPTURE-SETUP32 DISCARD host=%llu "
                            "dsp=%llu rtc=%llu effective_offset=64\n",
                            (unsigned long long)g_host_cycle,
                            (unsigned long long)svc_clk.dsp_steps,
                            (unsigned long long)svc_clk.rtc_mono);
                }
            }
            rf_capture_setup_trace_p27(now, svc_rf, readout_setup_p,
                                       setup_activated, setup_discarded);
#if C54X_DIAGNOSTIC_BUILD
            Dsp54RfScheduleSnapshot p27_schedule_before =
                dsp54_bridge_rf_schedule_snapshot(bc);
            uint32_t p27_fifo_count_before = svc_rf
                ? svc_rf->handset.fifo_count : 0u;
            uint32_t p27_fifo_generation_before = svc_rf
                ? svc_rf->handset.fifo_block_generation : 0u;
#endif
            /* Queued words retain the channel captured at production, even
             * after a later configuration untunes the receiver. Capture
             * activation above also selects an already latched image. Only
             * the pre-clock empty-FIFO fallback generates fresh RF here;
             * a clocked empty FIFO reports an underrun without sampling. */
            if (cobba_owner.handset->rx_enabled &&
                !cobba_owner.handset->fifo_count &&
                !cobba_owner.handset->fifo_clocked)
                dsp54_rf_synth_require_receiver(bc, "p27-direct");
            /* ROM6 FCCH hunt: the DSP hunt ISR waits on hunt-dwell P27
             * input while the bridge lattice is still pre-lock.  Scan
             * dwells (0032/0252/027A/029C) intentionally sweep every
             * channel, so off-cell noise there is correct and untouched.
             * Hunt dwells on the serving cell can otherwise observe an
             * unmodeled/off tune pipelined ahead of the demod drain
             * (NO_MATCH/UNTUNED/0), starving the hunt FIR (counter 3044
             * static, DSP-FN detached).  Serve the lab serving cell
             * (ARFCN 1, the BTS cfg in every guard) for those hunt
             * dwells only.  Gated on hunt/capture state (P03/P04/epoch),
             * never model identity; no DSP cell writes. */
            uint16_t p27_synth_ch = c54x_rf_channel(svc_rf);
            uint16_t p27_use_ch = p27_synth_ch;
            int p27_hunt_dwell = bc && g_rxstream_on &&
                bc->fcch_epoch_stage <= FCCH_EPOCH_READY &&
                g_port4_latch != 0x0032u && g_port4_latch != 0x0252u &&
                g_port4_latch != 0x027Au && g_port4_latch != 0x029Cu;
            if (p27_hunt_dwell &&
                (p27_synth_ch == 0xFFFDu || p27_synth_ch == 0xFFFEu ||
                 p27_synth_ch == 0u || p27_synth_ch > 1023u))
                p27_use_ch = 1u;
            CobbaRfSampleResult p27_result = cobba_rf_sample_result_at(
                &cobba_owner, p27_use_ch,
                (rf_observer && rf_observer->observer) ? rf_observer : NULL,
                &fcch_trace_coordinate);
            {
                Dsp54RfRuntime *rf_runtime = bc
                    ? bc->sem.rf_runtime : NULL;
                if (rf_runtime && rf_runtime->rx_conjugation.enabled) {
                    Dsp54DiagRxConjugationState *rx =
                        &rf_runtime->rx_conjugation;
                    int16_t raw_value;
                    int16_t returned_value;
                    memcpy(&raw_value, &p27_result.value, sizeof raw_value);
                    returned_value = raw_value;
                    int selected = dsp54_diag_rx_conjugation_apply(
                        rx, g_host_cycle,
                        p27_result.reason == COBBA_RF_SAMPLE_REASON_FIFO &&
                            p27_result.source == COBBA_RF_SAMPLE_SOURCE_FIFO &&
                            (p27_result.status & COBBA_RF_SAMPLE_STATUS_FIFO),
                        (p27_result.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) != 0u,
                        (p27_result.status &
                            (COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC |
                             COBBA_RF_SAMPLE_STATUS_CAPTURE)) != 0u,
                        p27_result.source_arfcn, p27_result.source_pos,
                        raw_value, &returned_value, NULL, NULL);
                    if (selected)
                        rv = (uint16_t)returned_value;
                    else
                        rv = p27_result.value;
                } else {
                    rv = p27_result.value;
                }
            }
#if C54X_DIAGNOSTIC_BUILD
            {
                int consumed_valid =
                    p27_result.reason != COBBA_RF_SAMPLE_REASON_RX_CLOSED &&
                    p27_result.reason != COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN;
                int fifo_valid =
                    p27_result.reason == COBBA_RF_SAMPLE_REASON_FIFO &&
                    (p27_result.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);

                dsp54_bridge_rf_schedule_fifo(bc,
                    DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER,
                    p27_schedule_before, g_host_cycle, svc_clk.rtc_mono,
                    svc_clk.dsp_steps,
                    fifo_valid ? p27_result.source_block : 0u,
                    fifo_valid ? p27_fifo_count_before : 0u,
                    fifo_valid && svc_rf ? svc_rf->handset.fifo_count : 0u,
                    fifo_valid ? p27_fifo_generation_before : 0u,
                    fifo_valid && svc_rf
                        ? svc_rf->handset.fifo_block_generation : 0u,
                    0u, 0u, consumed_valid, fifo_valid, fifo_valid);
            }
#endif
            p0000_window_p27(now, svc_rf, rv);
            ctsi_rx_edge_ledger_p27_setup(
                now, svc_rf, rv, readout_setup_p, setup_activated, setup_discarded);
            p27_source_trace_with_observer(now, &p27_result, join_observer);
            if (bc && svc_rf && p27_result.reason == COBBA_RF_SAMPLE_REASON_FIFO) {
                dsp54_bridge_pa09_probe_acquisition_drain(
                    bc, &cobba_owner);
            }
            /* The channel argument is fail-closed until an external MAD
             * synthesizer-control transaction owns it. */
            /* Observation-only state join for a selected ROM TDMA frame.
             * This is intentionally downstream of the FIFO pop and cannot
             * arm capture, clock a block, or change the returned sample. */
            {
                static int p27_state_init;
                static uint16_t p27_state_fn;
                static unsigned p27_state_n;
                static unsigned long long p27_state_after;
                static int p27_state_anypc;
                static unsigned p27_state_airfn;
                uint16_t p27_state_pc = 0u;
                if (!p27_state_init) {
                    const char *e = getenv("DSP54_P27STATE_FN");
                    const char *a = getenv("DSP54_P27STATE_AFTER");
                    const char *f = getenv("DSP54_P27STATE_AIRFN");
                    p27_state_init = 1;
                    if (e && *e)
                        p27_state_fn = (uint16_t)strtoul(e, NULL, 16);
                    if (a && *a)
                        p27_state_after = strtoull(a, NULL, 0);
                    p27_state_anypc = getenv("DSP54_P27STATE_ANYPC") ? 1 : 0;
                    if (f && *f)
                        p27_state_airfn = (unsigned)strtoul(f, NULL, 0);
                }
                if (p27_state_fn && g_dsp)
                    p27_state_pc = dsp54_diag_pc();
                /* TEMP-DIAG ROM6 P27 loop PCs (remove with verdict): the
                 * 0x33Cx set + 0x0913 FN gate are ROM4-specific (ROM6 reads
                 * P27 in its demod MAC loop at 0x3249..0x331C and never
                 * touches data 0x0913). FN 0xFFFF skips the 0x0913 match;
                 * AFTER gates on DSP steps so the 256-row cap lands late. */
                if (p27_state_fn && g_dsp &&
                    svc_clk.dsp_steps >= p27_state_after &&
                    (!p27_state_airfn ||
                     (svc_rf->radio.fn >= p27_state_airfn &&
                      svc_rf->radio.fn <= p27_state_airfn + 3u)) &&
                    (p27_state_fn == 0xFFFFu ||
                     dsp54_diag_data_peek(g_dsp, 0x0913u) == p27_state_fn) &&
                    (p27_state_anypc ||
                     p27_state_pc == 0x33C9u || p27_state_pc == 0x33CFu ||
                     p27_state_pc == 0x33D5u || p27_state_pc == 0x33DBu ||
                     p27_state_pc == 0x3249u || p27_state_pc == 0x324Fu ||
                     p27_state_pc == 0x3255u || p27_state_pc == 0x325Bu ||
                     p27_state_pc == 0x32CDu || p27_state_pc == 0x32D0u ||
                     p27_state_pc == 0x32D3u || p27_state_pc == 0x32D6u ||
                     p27_state_pc == 0x330Au || p27_state_pc == 0x3310u ||
                     p27_state_pc == 0x3316u || p27_state_pc == 0x331Cu) &&
                    p27_state_n < 256u) {
                    CobbaRfCaptureSetupState cap;
                    uint64_t src_qs = 0u;
                    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
                    char src_burst = '-', src_lane = '-';
                    int have_source = cobba_rf_last_sample_source(&cobba_owner,
                        &src_qs, &src_fn, &src_pos, &src_burst, &src_lane,
                        &src_block);
                    cobba_rf_capture_setup_state(&cobba_owner, &cap);
                    fprintf(stderr,
                            "[dsp54] P27STATE #%u host=%llu dsp=%llu fn=%04x "
                            "pc=%04x rv=%04x empty=%u from_fifo=%u rx=%u rdarm=%u "
                            "p29=%u cap=e%u v%u a%u tok=%u pending=%u "
                            "cur=%u/%u fifo=g%u n%u src=%u/%llu/%u/%u/%c/%c/b%u\n",
                            p27_state_n++,
                            (unsigned long long)g_host_cycle,
                            (unsigned long long)svc_clk.dsp_steps,
                            p27_state_fn, p27_state_pc, rv,
                            cobba_rf_last_sample_empty(&cobba_owner) ? 1u : 0u,
                            cobba_rf_last_sample_from_fifo(&cobba_owner) ? 1u : 0u,
                            g_rxstream_on ? 1u : 0u,
                            g_rf_capture_readout_armed ? 1u : 0u,
                            g_bc->capture_p29_stage, cap.capture_epoch,
                            cap.capture_valid, cap.capture_active,
                            cap.token_valid, cap.setup_pending,
                            cap.capture_cursor, cap.capture_count,
                            cap.fifo_block_generation, cap.fifo_count,
                            have_source ? 1u : 0u,
                            (unsigned long long)src_qs, src_fn, src_pos,
                            src_burst ? src_burst : '-',
                            src_lane ? src_lane : '-', src_block);
                }
            }
            /* Observer-only physical handoff ledger.  It sees the exact
             * value returned to the native DSP and cannot alter the FIFO,
             * timing, assignment, or equalizer state. */
            if (cobba_rf_ua_vectortrace_enabled(&cobba_owner))
                cobba_rf_ua_vectortrace_ingest(&cobba_owner,
                    rv, g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u,
                    cobba_rf_last_sample_empty(&cobba_owner));
            rf_window_note_read(rv);
            if (g_rfprodtrace && g_dsp && g_rfprodtrace_n < 4096u) {
                CobbaRfContractState rf;
                uint64_t src_qs = 0;
                uint32_t src_fn = 0, src_pos = 0, src_block = 0;
                char src_burst = '-', src_lane = '-';
                dsp54_diag_rf_contract_state(&rf);
                uint16_t prod_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
                uint16_t prod_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                int src_valid = cobba_rf_last_sample_source(&cobba_owner,
                    &src_qs, &src_fn, &src_pos, &src_burst, &src_lane,
                    &src_block);
                /* Skip boot/RSSI traffic: the join is specifically the
                 * post-SCH descriptor-0040/0050 receive producer. */
                if (prod_desc == 0x0040u || prod_desc == 0x0050u) {
                    fprintf(stderr,
                            "[dsp54] RFPROD #%u host=%llu rtc=%llu dsp=%llu "
                            "pc=%04x b1=%04x mode=%04x desc=%04x "
                            "p0f_gen=%llu p0f_deadline=%llu "
                            "rf=%u/%u/%c fifo=%u master_qs=%llu "
                            "src_valid=%u src_qs=%llu src=%u/%u/%c/%c "
                            "src_block=%u\n",
                            ++g_rfprodtrace_n,
                            (unsigned long long)g_host_cycle,
                            (unsigned long long)svc_clk.rtc_mono,
                            (unsigned long long)svc_clk.dsp_steps,
                            dsp54_diag_pc(), dsp54_diag_data_peek(g_dsp, 0x00B1u),
                            prod_mode, prod_desc,
                            (unsigned long long)g_ctsi_port0f_generation,
                            (unsigned long long)g_slottimer_deadline,
                            rf.frame, rf.pos, rf.burst ? rf.burst : '-',
                            rf.fifo_count, (unsigned long long)rf.master_qs,
                            src_valid ? 1u : 0u,
                            (unsigned long long)src_qs, src_fn, src_pos,
                            src_burst ? src_burst : '-',
                            src_lane ? src_lane : '-', src_block);
                }
            }
            if (g_rflog && g_dsp) {
                static uint32_t last_f_fn = UINT32_MAX;
                static unsigned nflog;
                uint32_t rt = dsp54_diag_rf_time() - 1u;
                uint32_t fn = dsp54_diag_rf_last_frame();
                if (dsp54_diag_rf_last_pos() == 0u && fn != last_f_fn &&
                    dsp54_diag_rf_last_burst() == 'F' && nflog++ < 512) {
                    last_f_fn = fn;
                    fprintf(stderr,
                            "[rf] FCCHSTART fn=%u block=%u mode=%u pc=%04x time=%u\n",
                            fn, dsp54_diag_data_peek(g_dsp, 0x1257),
                            dsp54_diag_data_peek(g_dsp, 0xAC), dsp54_diag_pc(), rt);
                }
            }
        }
        else {
#if C54X_DIAGNOSTIC_BUILD
            dsp54_bridge_rf_schedule_fifo(bc,
                DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER,
                dsp54_bridge_rf_schedule_snapshot(bc), g_host_cycle,
                svc_clk.rtc_mono, svc_clk.dsp_steps, 0u, 0u, 0u,
                0u, 0u, 0u, 0u, 0, 0, 0);
#endif
            rv = cob ? cob_in : (g_p27_on ? g_p27_val : 0);
            if (svc_rf && rf_observer && rf_observer->observer)
                cobba_rf_sample_observe_returned(svc_rf,
                    svc_rf->handset.synth_arfcn, rv,
                    COBBA_RF_SAMPLE_STATUS_DISABLED, rf_observer);
        } }
    else if (pa == 0x21 && cob) { rv = cob_in; }   // codec ADC sample (mic in)
    // COBBA parallel datapath reads (MFI; see the g_cobba_par block). All return 0 with the
    // model OFF — identical to the historical unmodelled behaviour.
    else if (pa == 0x0Du && ctsi_frame_counter_selected(bc)) {
        uint16_t count = 0u;
        Dsp54RfCounterStatus status = dsp54_bridge_rf_counter_read(
            &bc->rf_frame_counter, svc_clk.rtc_mono, &count);
        /* The counter input is held reset at zero until both top and load have
         * been programmed. It never falls through to COBBA AGC. */
        rv = status == DSP54_RF_COUNTER_OK ? count : 0u;
    }
    else if (pa == 0x0Du && ctsi_rom4_profile_selected(bc)) {
        cobba_par_lazy();
        if (g_cobba_par.on) {
            rv = (uint16_t)(g_cobba_par.agc & 0x3FFF);
            /* After the SCH receiver closes, ROM4 reads the handset-local
             * quarter-symbol count before committing the epoch over PA01. */
            if (bc->fcch_epoch_stage == FCCH_EPOCH_CAPTURED &&
                bc->fcch_epoch_origin_qs && !g_cobba_par.pin_agc) {
                const uint64_t scale = g_slottimer_scale > 0
                    ? (uint64_t)g_slottimer_scale : GSM_QS_PER_MCU_CYCLE;
                const uint64_t clock_qs = now.mono_cycles / scale;
                const uint32_t period = (uint32_t)g_slottimer_framelen + 1u;
                if (period > 1u && clock_qs >= bc->fcch_epoch_origin_qs)
                    rv = (uint16_t)((clock_qs - bc->fcch_epoch_origin_qs) % period);
            }
            if (g_cobbalog) fprintf(stderr, "[cobba] PAR port(0Dh) -> 0x%04X  dsp_pc=0x%04X\n",
                                    rv, dsp54_diag_pc());
        }
        /* Join the PA0D read to the firmware's subsequent timer arm. */
        hot_env_lazy();
        if (g_hot_env.ctsi_port0d_trace && g_ctsi_port0d_trace_n < 256u &&
            ctsi_trace_window_matches()) {
            Dsp54Status st;
            CobbaRfContractState rf;
            uint16_t mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
            uint16_t desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
            uint16_t idx = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FEu) : 0u;
            uint16_t limit = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FFu) : 0u;
            uint16_t state = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x195Bu) : 0u;
            uint16_t local_fn = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x0913u) : 0u;
            uint16_t local_t3 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x0915u) : 0u;
            uint16_t phase = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x193Du) : 0u;
            uint16_t saved10 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1977u) : 0u;
            uint16_t raw10 = (uint16_t)(svc_clk.rtc_mono / 12u);
            memset(&st, 0, sizeof st);
            if (g_dsp)
                dsp54_diag_status(g_dsp, &st);
            dsp54_diag_rf_contract_state(&rf);
            fprintf(stderr,
                    "[dsp54] CTSI-PORT0D-RD #%u rtc=%llu host=%llu dsp=%llu "
                    "pc=%04x rv=%04x mode=%04x desc=%04x idx=%04x limit=%04x "
                    "state=%04x local=%04x/t3=%04x phase=%04x saved10=%04x raw10=%04x "
                    "p0f_last=%04x p0f_gen=%llu p0f_deadline=%llu "
                    "epoch_gen=%llu air=%u/%u/%c ifr=%04x imr=%04x st_ifr_known=%04x\n",
                    ++g_ctsi_port0d_trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    g_dsp ? st.pc : 0u, rv, mode, desc, idx, limit, state,
                    local_fn, local_t3, phase, saved10, raw10,
                    g_ctsi_port0f_last_write,
                    (unsigned long long)g_ctsi_port0f_generation,
                    (unsigned long long)g_slottimer_deadline,
                    (unsigned long long)g_ctsi_trace_epoch_generation,
                    rf.frame, rf.pos, rf.burst ? rf.burst : '-', st.ifr, st.imr, st.ifr_known);
        }
    }
    else if (pa == 0x0Du) {
        /* ROM3 and an unresolved image have no selected PA13 contract.
         * Do not silently borrow ROM4's nominal AGC value. */
        rv = 0u;
        if (bc)
            dsp54_bridge_rf_counter_unbound_read(
                &bc->rf_frame_counter,
                ctsi_counter_stamp(bc, svc_clk.rtc_mono));
    }
    else if (pa == 0x38) { cobba_par_lazy();                    // bus status + latched path selector
        rv = (uint16_t)(g_cobba_par.status | (g_cobba_par.latch[8] & 0x0010));
        if (bc && bc->p39.fire_result && !g_cobba_par.pin_status)
            rv = (uint16_t)((rv & ~COBBA_P39_FIRE_STATUS_MASK) |
                            (bc->p39.fire_result & COBBA_P39_FIRE_STATUS_MASK));
    }
    else if (pa == 0x39) { cobba_par_lazy();                    // RX I/Q burst sample / block result
        if (g_cobba_par.on) {
            if (!cobba_p39_read(&rv))
                rv = g_cobba_par.iq;
        } }
    else if (pa == 0x3A || pa == 0x3B) { cobba_par_lazy();      // FIRE correction readback
        if (g_cobba_par.on) {
            const bool position = pa == 0x3A;
            const bool pinned = position ? g_cobba_par.pin_meas_a : g_cobba_par.pin_meas_b;
            if (bc && bc->p39.fire_result == COBBA_P39_FIRE_CORRECTABLE && !pinned)
                rv = position ? bc->p39.fire_error_position : bc->p39.fire_error_mask;
            else
                rv = (position ? g_cobba_par.meas_a : g_cobba_par.meas_b) & 0x0FFFu;
        } }
    else if (pa == DSP54_ACCIF_RX_PORT) {
        (void)dsp54_accessory_read(&bc->accessory, dsp54_bridge_accif_baud(bc), &rv);
    }
    else if (pa == 0x36) {
        rv = cobba_parallel_control_read();
    }
    /* Port 0x36 transaction-DONE (bit14): the resident polled handshake at
     * 0x9129 (write cmd + P0-bit4 strobe, poll bit14, read back) runs with
     * INTM=1, so no ISR can complete it asynchronously — on silicon it must
     * finish within microseconds, i.e. a combinational DONE as seen by the
     * polling loop. Entry checks on bits 11/12 stay idle-clear (no spurious
     * transactions). Models whose DSP never enters 0x9129 (no op=4C-class
     * command) never observe bit14 — verified no-op for 5110/6110/6150. */
    /* PA1/PA2 are peripheral request/mask registers. API854/855 are shared
     * payload, including ROM4 COBBA commands; acknowledgements cannot edit them. */
    else if (pa == 0x00) { rv = g_port0_latch; }
    else if (pa == 0x01 && bc) {
        rv = dsp54_bridge_request_ports_independent(bc)
            ? dsp54_bridge_requests_read_pa1(bc)
            : (g_dsp ? dsp54_hpi_read(g_dsp, g_port1_addr)
                     : mcu_word(svc_mem, g_port1_addr));
        /* The ROM4 ISR observes the same bit1 event latch as CMDLEVEL. */
        /* A completed SCH capture is committed only when the host-interface
         * cause word exposes the subsequent MDISND request.  P03-close plus
         * this external bit-1 handshake replaces the former resident
         * descriptor/PC observer. */
        if ((rv & 0x0002u) &&
            g_bc->fcch_epoch_stage == FCCH_EPOCH_CAPTURED &&
            ctsi_sch_epoch_commit(now, svc_rf,
                                  g_bc->fcch_epoch_origin_qs))
            g_bc->fcch_epoch_stage = FCCH_EPOCH_LOCKED;
    }
    else if (pa == 0x02 && bc) {
        if (dsp54_bridge_request_ports_independent(bc)) {
            if (!dsp54_bridge_requests_read_pa2(bc, now, &rv))
                dsp54_diag_irq_contract_terminate(); /* Never fabricate a guest mask. */
        } else {
            rv = g_dsp ? dsp54_hpi_read(g_dsp, g_port2_addr)
                       : mcu_word(svc_mem, g_port2_addr);
        }
    }
    else if (pa == 0x03) {
        /* P03 exposes the peripheral output latch to the ROM's deliberate
         * PORTR/OR/PORTW and PORTR/AND/PORTW sequences. The active P0F
         * completion edge clears transfer-active in this latch before the
         * close transaction; no arbitrary HPI/DSP-private cell participates. */
        rv = g_port3_latch;
        if (g_hot_env.ctsi_p03_completion_trace && bc &&
            svc_clk.dsp_steps >= 135000000u) {
            static unsigned p03_completion_read_n;
            uint16_t pc = dsp54_diag_pc();
            if (p03_completion_read_n < 8192u) {
                ++p03_completion_read_n;
                fprintf(stderr,
                        "[dsp54] P03-COMPLETION-READ #%u pc=%04x "
                        "value=%04x rtc=%llu dsp=%llu\n",
                        p03_completion_read_n, pc, rv,
                        (unsigned long long)svc_clk.rtc_mono,
                        (unsigned long long)svc_clk.dsp_steps);
            }
        }
    }
    else if (pa == 0x0C) {
        /* Bench-proven writable readback mask (see port0c_latch). */
        rv = (uint16_t)(g_port0c_latch & 0x003Cu);
    }
    else if (pa == 0x13) {
        /* Bench-proven writable readback mask 0x000F (see port13_latch). */
        rv = (uint16_t)(g_port13_latch & 0x000Fu);
    }
    /* The p0E adjustment vector captures ports 13/14/15, then compares its
     * p15 sample with the p10 snapshot in [0x06E9] before it reads p0E back.
     * They are deliberately still unmodelled here (rv stays the historical
     * zero); this bounded ledger records the missing input contract before a
     * timing value is invented. */
    if (pa >= 0x13u && pa <= 0x15u) {
        ctsi_port1315_trace(now, 0, pa, rv);
    }
    if (g_log) fprintf(stderr, "[dsp54] PORTR pa=0x%02X -> 0x%04X\n", pa, rv);
    // The cmd ISR (0x35B9) computes cmd=(~port2)&port1 from these reads — log them with the
    // DSP PC so each ISR invocation's dispatched bitmask is visible (capped: idle may poll).
    dsp54_diag_commlog_portr(svc_clk.dsp_steps, pa, rv);
    portledger_emit(now, pa, 'R', rv, 0, 0u);
    p29trace_emit(now, svc_rf, 'R', pa, rv);
    ctsi_rx_edge_ledger_port(now, svc_rf, 0, pa, rv);
    return rv;
}

/* The 0x44EE radio-control bootstrap and the later recurrent 0x04/0x05/
 * 0x07..0x0B control writes are the first unresolved cluster both statically
 * adjacent to CTSI setup and dynamically present before the immutable-BTS
 * xCCH cadence failure.  This is deliberately a read-only, PC-gated ledger:
 * it records post-write bridge state rather than inventing individual port
 * meanings.  In particular, it must stay out of port-0x27 / codec and steady
 * port-0x03 hot paths even when enabled. */

static unsigned port040b_static_repeat_after(uint16_t pc)
{
    switch (pc) {
    case 0x44ADu: return 6u;   /* RX enable: repeat(#6); nop */
    case 0x44BEu: return 14u;  /* RX disable: repeat(#0e); nop */
    case 0x44FFu: return 10u;
    case 0x4508u:
    case 0x450Du:
    case 0x4512u:
    case 0x4517u:
    case 0x451Cu:
    case 0x4528u:
    case 0x452Du:
    case 0x4532u: return 14u;
    case 0x4521u:
    case 0x453Du: return 12u;
    case 0x4544u: return 11u;
    case 0x096Eu: return 8u;
    case 0x0A8Eu:
    case 0x0A9Eu: return 13u;
    case 0x3715u: return 3u;
    case 0x4486u: return 13u;
    case 0x448Eu: return 14u;
    case 0x4494u: return 11u;
    case 0x44CEu: return 12u;
    case 0x44D6u: return 9u;
    case 0x75E2u: return 14u;
    case 0x75E8u: return 13u;
    case 0x75EFu: return 4u;
    case 0xA242u: return 5u;
    default: return 0u;        /* p02 @44FA has no following RPT */
    }
}

/* The admission observer can be scoped to a late host-cycle frontier so
 * startup P03 churn does not consume the bounded output.  This is trace
 * filtering only; the value is never consulted by timer or FIFO behavior. */
static int port040b_trace_low_rate_pa(uint16_t pa)
{
    switch (pa) {
    case 0x04u:
    case 0x05u:
    case 0x07u:
    case 0x08u:
    case 0x09u:
    case 0x0Au:
    case 0x0Bu:
    case 0x0Du:
    case 0x0Eu:
        return 1;
    default:
        return 0;
    }
}

static const char *port040b_trace_kind(uint16_t pc, uint16_t pa)
{
    if ((pc == 0x44ADu || pc == 0x44BEu) && pa == 0x03u)
        return "rx-window";
    if (pc >= 0x44FAu && pc <= 0x4544u)
        return "bootstrap";
    switch (pa) {
    case 0x04u:
    case 0x05u:
    case 0x07u:
    case 0x08u:
    case 0x09u:
    case 0x0Au:
    case 0x0Bu:
        return "recurrent";
    default:
        return NULL;
    }
}

static void port040b_trace(Dsp54MachineStamp now, uint16_t pa, uint16_t val)
{
    Dsp54Status st;
    CobbaRfContractState rf;
    uint16_t pc;
    uint16_t mode, desc, idx, limit, state;
    uint16_t local_fn, local_slot, local_phase;
    uint16_t raw_p10, returned_p10;
    const char *kind;

    if (!g_hot_env.port040b_trace || !g_dsp)
        return;
    {
        static int pa_filter_init;
        static int pa_filter;
        if (!pa_filter_init) {
            const char *f = getenv("DSP54_PORT040BTRACE_PA");
            pa_filter_init = 1;
            pa_filter = f && *f ? (int)strtol(f, NULL, 0) : -1;
        }
        if (pa_filter >= 0 && pa != (uint16_t)pa_filter)
            return;
    }
    pc = dsp54_diag_pc();
    kind = port040b_trace_kind(pc, pa);
    if (!kind)
        return;
    desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
    if (g_hot_env.port040b_trace_post0050 && desc != 0x0050u)
        return;
    if (g_port040b_trace_n >= 768u)
        return;

    memset(&st, 0, sizeof(st));
    dsp54_diag_status(g_dsp, &st);
    dsp54_diag_rf_contract_state(&rf);
    mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
    idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
    limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
    state = dsp54_diag_data_peek(g_dsp, 0x195Bu);
    local_fn = dsp54_diag_data_peek(g_dsp, 0x0913u);
    local_slot = dsp54_diag_data_peek(g_dsp, 0x0915u);
    local_phase = dsp54_diag_data_peek(g_dsp, 0x193Du);
    raw_p10 = (uint16_t)((now.mono_cycles / 12u) & 0xffffu);
    returned_p10 = ctsi_port10_return_value(now);

    dsp54_ports_trace_port040b(++g_port040b_trace_n, kind,
                                 now.mono_cycles, g_host_cycle, now.dsp_steps,
                                 pc, pa, val,
                                 port040b_static_repeat_after(pc),
                                 g_rxstream_on, mode, desc, idx, limit, state,
                                 local_fn, local_slot, local_phase,
                                 g_ctsi_port0e_last_write,
                                 g_ctsi_port0f_last_write,
                                 g_ctsi_port0f_generation,
                                 g_slottimer_deadline, g_slottimer_qs,
                                 raw_p10, returned_p10, g_slottimer_framelen,
                                 &rf, st.ifr, st.ifr_known, st.imr);
}

void dsp54_bridge_port_write_dispatch(void *opaque, Dsp54BridgeCtx *bc,
                                      uint16_t pa, uint16_t val,
                                      int writer_pc_available,
                                      uint16_t writer_pc) {
    DspClock svc_clk = bc ? bc->tick_svc.clock : (DspClock){ 0u, 0u };
    DspMem svc_mem = bc ? bc->tick_svc.mem : (DspMem){ NULL, 0u };
    DspIrq svc_irq = bc ? bc->tick_svc.irq : (DspIrq){ NULL, NULL, NULL };
    DspRadioPort svc_radio = bc ? bc->tick_svc.radio : (DspRadioPort){ 0 };
    CobbaRfState *svc_rf = svc_radio.rf;
    Dsp54MachineStamp now = { svc_clk.rtc_mono, svc_clk.dsp_steps };
    uint64_t ctsi_candidate_p0f_old_deadline = g_slottimer_deadline;
    uint64_t ctsi_candidate_p0f_old_generation = g_ctsi_port0f_generation;
    uint16_t ctsi_candidate_p0f_old_word = g_ctsi_port0f_last_write;
    uint16_t ctsi_candidate_p0f_old_active_word = bc ? bc->ctsi_port0f_active_value : 0u;
    uint64_t rx_edge_rf_before = g_rf_block_next;
    uint16_t p03_old = g_port3_latch;
    uint16_t p04_old = g_port4_latch;
    CobbaRfContractState alignment_before;
    int alignment_before_valid = 0;
    int p27_tx_event;
    int frame_counter_selected = ctsi_frame_counter_selected(bc);
    int timed_output_selected = dsp54_bridge_timed_output_selected(bc);
    int rom4_legacy_timer = ctsi_rom4_profile_selected(bc);
    int pa09_topology = dsp54_rf_topology_has_pa09(svc_radio.rf_topology);
    int pa09_scheduler = dsp54_bridge_pa09_scheduler_owned(bc);
    int pa09_close_replay_irq = 0;
    if (pa == 0x03u && ((p03_old ^ val) & 1u) && svc_rf &&
        dsp54_diag_rf_alignment_trace_enabled())
        alignment_before_valid = dsp54_diag_rf_alignment_snapshot(
            &alignment_before);
    port_lazy();
    p27_tx_event = dsp54_p27_tx_observe(bc, pa, val);
    (void)p27_tx_event;
    p27_write_trace_observe(now, pa, val);
    /* pa4 measurement-engine: drain a due completion first (a re-strobe
     * supersedes it below), then track this write for the strobe
     * signature. The write gap and device dwell use elapsed DSP clocks. */
    {
        uint32_t eng_clock = (uint32_t)dsp54_elapsed_cycles(bc ? bc->dsp : NULL);
        cobba_meas_engine_drain(bc, eng_clock);
        if (!(timed_output_selected && pa == 0x04u))
            cobba_meas_engine_on_write(bc, pa, eng_clock);
    }
    /* PA09 arms the topology-owned compare scheduler after the ordinary
     * measurement-hook side effect; port writes never emit samples directly. */
    if (pa == 0x09u && bc) {
        if (bc->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED)
            dsp54_bridge_pa09_probe_configure(
                bc, (Dsp54RfTopology)svc_radio.rf_topology);
        if (dsp54_bridge_pa09_scheduler_owned(bc)) {
            /* ROM6 (3310 proven 2026-10-28, fwd-tree latch @44942384 with the
             * three lifecycle calls gated off): the pa09 acquisition lifecycle
             * starves the DSP radio task (5x fewer frame INT0s, no op=83). ROM4
             * keeps the full lifecycle byte-identical. */
            if (!dsp54_bridge_requests_selected(bc)) {
                CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(svc_rf);
                dsp54_bridge_pa09_probe_guest_arm(
                    bc, &cobba_owner9, g_rxstream_on != 0u);
            }
            (void)dsp54_bridge_pa09_probe_arm(bc, val, now, g_host_cycle);
        }
    }
    portledger_emit(now, pa, 'W', val, writer_pc_available, writer_pc);
    p29trace_emit(now, svc_rf, 'W', pa, val);
    if (g_log) fprintf(stderr, "[dsp54] PORTW pa=0x%02X val=0x%04X\n", pa, val);
    (void)dsp54_bridge_timed_output_port_write(bc, pa, val, now, g_host_cycle);
    Dsp54RfCounterEqualityPolicy counter_policy =
        pa >= 0x0du && pa <= 0x0fu && frame_counter_selected
        ? dsp54_bridge_counter_write_policy(bc, now)
        : DSP54_RF_COUNTER_INCLUDE_CURRENT;
    if (pa == 0x0Du && (frame_counter_selected || pa09_topology)) {
        Dsp54RfCounterStatus status;
        /* ROM6 board probe B13 observed the PA0D/PA0E register mask. */
        if (frame_counter_selected)
            val &= 0x3fffu;
        slottimer_lazy();
        status = dsp54_bridge_rf_counter_write_load(
            &bc->rf_frame_counter, val, svc_clk.rtc_mono);
        if (status != DSP54_RF_COUNTER_OK)
            dsp54_bridge_rf_counter_reject(
                &bc->rf_frame_counter,
                ctsi_counter_stamp(bc, svc_clk.rtc_mono),
                DSP54_RF_COUNTER_OP_LOAD, val, status);
        if (frame_counter_selected)
            ctsi_frame_counter_schedule(
                bc, svc_clk.rtc_mono, counter_policy,
                DSP54_RF_COUNTER_OP_LOAD, val, status);
        if (status == DSP54_RF_COUNTER_OK) {
            if (frame_counter_selected)
                dsp54_bridge_timed_output_counter_reprogrammed(
                    bc, now, g_host_cycle);
            if (pa09_scheduler)
                dsp54_bridge_pa09_probe_counter_reprogrammed(
                    bc, now, g_host_cycle);
        }
    }
    /* ROM6 acquisition probe (single-shot, RACH-gated). Counts
     * once-per-frame P0E=0x1387 punches at stable phase under the ROM6
     * protocol only, then performs one validated-SCH handoff — but only
     * after the handset has RACHed. Rationale: a stale-lock reaper
     * (synth_tx_release_stale_lock) clears any lock with no RACH within
     * 51 frames, and ROM6's first LU RACH comes hundreds of frames after
     * the tick disciplines; committing before the phone proves air would
     * strand an unlocked-but-armed receiver. A received RACH proves the
     * handset hears BCCH and reaches us, so the handoff immediately
     * serves the AGCH/SDCCH that follow — BTS-side registration visibly
     * drives readiness. No re-arm (single-shot). Observable through the
     * existing mapping-lock trace (RFLOG); no new logging calls
     * (DEBT-DIAG-001). */
    if (pa == 0x0Eu && timed_output_selected && svc_rf) {
        Dsp54BridgeCtx *acq = g_bc;
        if (acq && val == 0x1387u && !acq->rom6_acq_committed) {
            uint64_t punch_rtc = svc_clk.rtc_mono;
            uint32_t punch_phase = (uint32_t)(punch_rtc % 60000u);
            uint64_t delta = acq->rom6_acq_last_punch_rtc ?
                punch_rtc - acq->rom6_acq_last_punch_rtc : 0u;
            uint32_t phase_d = punch_phase >= acq->rom6_acq_phase_ref ?
                punch_phase - acq->rom6_acq_phase_ref :
                punch_phase + 60000u - acq->rom6_acq_phase_ref;
            int period_ok = delta >= 59880u && delta <= 60120u;
            int phase_ok = phase_d <= 600u || phase_d >= 59400u;
            if (acq->rom6_acq_train == 0u || (period_ok && phase_ok)) {
                if (acq->rom6_acq_train == 0u)
                    acq->rom6_acq_phase_ref = punch_phase;
                if (acq->rom6_acq_train < 8u)
                    ++acq->rom6_acq_train;
            } else {
                acq->rom6_acq_train = 1u;
                acq->rom6_acq_phase_ref = punch_phase;
            }
            acq->rom6_acq_last_punch_rtc = punch_rtc;
            /* Liveness is inherent: the train only reaches 8 on eight
             * consecutive frame-period punches, and this block runs on
             * each punch. */
            if (acq->rom6_acq_train >= 8u) {
                CobbaRfOwner acq_owner =
                    cobba_rf_owner_from_state(svc_rf);
                if (cobba_rf_enabled(&acq_owner) &&
                    acq_owner.bts_locked && !*acq_owner.bts_locked &&
                    acq_owner.bts &&
                    acq_owner.bts->rach.request_count > 0u) {
                    cobba_rf_align_sch(&acq_owner);
                    cobba_meas_join_update(g_bc,
                        acq_owner.handset ?
                        acq_owner.handset->synth_arfcn : 0u);
                    cobba_rf_ctsi_sync_consume(&acq_owner);
                    acq->rom6_acq_committed = 1u;
                }
            }
        }
    }
    if (pa == 0x00) { g_port0_latch = val; }
    if (pa == 0x03) { g_port3_latch = val; }
    if (pa == 0x0C) { g_port0c_latch = (uint16_t)(val & 0x003Cu); }
    if (pa == 0x13) { g_port13_latch = (uint16_t)(val & 0x000Fu); }
    if (pa == 0x04) {
        g_port4_latch = val;
        /* Reprogramming an open FIFO to the deferred hunt replaces its
         * current short-block deadline with the pending long compare. */
        if (rom4_legacy_timer && g_hot_env.ctsi_rx_block_clock &&
            g_rxstream_on && g_rf_block_next && p04_old != val &&
            ctsi_rx_deferred_block_profile_active())
            dsp54_bridge_rf_block_deadline_set(bc, 0u);
        if (!timed_output_selected) {
            if (val != 0x0834u)
                g_bc->rf_block_irq_owner = 0u;
            g_bc->ctsi_p29_sweep_state = 0u;
            g_bc->ctsi_p29_image_state = 0u;
        }
    }
    /* Recover the FCCH-derived CTSI epoch from the refinement transaction and
     * handset-local CTSI time. Its P03 falling edge establishes the containing
     * local GSM frame. The later ordered P29 receive transaction selects the
     * SCH shadow-bank commit below, independently of calibration DAC bits. No
     * DSP PC/DARAM, MCU state, descriptor, mode or BTS cursor participates. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(svc_rf);
    if (svc_rf && cobba_rf_enabled(&cobba_owner)) {
        static unsigned fcch_epoch_trace_n;
        int fcch_epoch_trace = g_hot_env.ctsi_fcch_epoch_trace;
        uint64_t scale = g_slottimer_scale > 0
                       ? (uint64_t)g_slottimer_scale : 12u;
        int sweep_complete = ctsi_measurement_p29_sweep_complete(
            g_bc->ctsi_p29_sweep_state);
        if (pa == 0x03u && (p03_old & 1u) && !(val & 1u) &&
            (g_bc->fcch_epoch_stage == FCCH_EPOCH_IDLE ||
             g_bc->fcch_epoch_stage == FCCH_EPOCH_REFINEMENT ||
             g_bc->fcch_epoch_stage == FCCH_EPOCH_READY)) {
            uint64_t origin_qs = 0u;
            uint64_t close_qs = svc_clk.rtc_mono / scale;
            /* Carry this same lifecycle decision into pre-traffic bank
             * release below; the P29 numeric sweep must not override it. */
            sweep_complete = ctsi_fcch_refinement_complete(
                g_bc->fcch_epoch_stage, g_port4_latch,
                g_bc->ctsi_port0f_active_value,
                g_bc->ctsi_port0f_active_phasebank);
            int detector_terminal = ctsi_fcch_sweep_origin(
                close_qs, sweep_complete, &origin_qs);
            if (detector_terminal) {
                g_bc->fcch_epoch_origin_qs = origin_qs;
            } else if (g_bc->fcch_epoch_stage != FCCH_EPOCH_READY) {
                /* Other receive profiles do not invalidate a completed,
                 * still-uncommitted refinement window. */
                g_bc->fcch_epoch_origin_qs = 0u;
                g_bc->fcch_epoch_p29_stage = 0u;
            }
            g_bc->fcch_epoch_stage = ctsi_fcch_close_stage(
                g_bc->fcch_epoch_stage, detector_terminal);
            if (fcch_epoch_trace &&
                (detector_terminal || fcch_epoch_trace_n++ < 512u))
                fprintf(stderr,
                        "[dsp54] CTSI-FCCH-SWEEP edge=p03-close qs=%llu "
                        "complete=%u terminal=%u origin=%llu "
                        "p03=%04x->%04x p04=%04x stage=%u\n",
                        (unsigned long long)close_qs,
                        (unsigned)sweep_complete,
                        (unsigned)detector_terminal,
                        (unsigned long long)g_bc->fcch_epoch_origin_qs,
                        p03_old, val, g_port4_latch,
                        (unsigned)g_bc->fcch_epoch_stage);
        }
        if (pa == 0x03u && (p03_old & 1u) && !(val & 1u) &&
            g_bc->fcch_epoch_stage == FCCH_EPOCH_COMMITTED)
            g_bc->fcch_epoch_stage = FCCH_EPOCH_CAPTURED;
        if (pa == 0x03u && (p03_old & 1u) && !(val & 1u)) {
            /* The first traffic close only records that traffic has been
             * observed.  The serving-return tuple below is the separate edge
             * which hands the retained 5000-qs P0F bank back to the visible
             * counter.  Run both before generic capture/sweep cleanup so that
             * cleanup cannot consume the ownership latch. */
            (void)dsp54_ctsi_p0f_traffic_mark(
                g_bc, p03_old, val, p04_old);
            (void)dsp54_ctsi_p0f_serving_return(
                g_bc, p03_old, val, p04_old);
            int completed_phase_capture =
                ctsi_rx_frame_hold_begin(
                    g_port4_latch, g_bc->ctsi_port0f_active_value,
                    g_bc->ctsi_port0f_active_phasebank != 0u);
            if (sweep_complete &&
                g_bc->ctsi_port0f_phasebank_selected ==
                    DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC) {
                /* A completed ordinary P29 sweep may release only its own
                 * pre-traffic selection.  In particular it must never reset
                 * state 2 after the exact traffic close was observed. */
                g_bc->ctsi_port0f_phasebank_selected =
                    DSP54_CTSI_P0F_SELECTED_OFF;
                if (g_hot_env.ctsi_p29_sweep_trace)
                    fprintf(stderr,
                            "[dsp54] CTSI-P29-SWEEP release edge=p03-close "
                            "host=%llu dsp=%llu p03=%04x p04=%04x\n",
                            (unsigned long long)svc_clk.rtc_mono,
                            (unsigned long long)svc_clk.dsp_steps,
                            val, g_port4_latch);
            }
            g_bc->ctsi_p29_sweep_state = 0u;
            g_bc->ctsi_p29_image_state = 0u;
            if (completed_phase_capture)
                g_bc->ctsi_rx_frame_hold = 1u;
        }
        if (pa == 0x29u && g_bc->fcch_epoch_stage == FCCH_EPOCH_READY) {
            uint16_t old_p29_stage = g_bc->fcch_epoch_p29_stage;
            int p29_terminal = ctsi_fcch_p29_sequence_advance(
                &g_bc->fcch_epoch_p29_stage, val,
                (g_port3_latch & 1u) != 0, g_port4_latch);
            if (g_hot_env.ctsi_fcch_epoch_trace)
                fprintf(stderr,
                        "[dsp54] CTSI-FCCH-P29 val=%04x seq=%u->%u "
                        "terminal=%u qs=%llu p03=%04x p04=%04x "
                        "mode=%04x desc=%04x\n",
                        val, old_p29_stage, g_bc->fcch_epoch_p29_stage,
                        (unsigned)p29_terminal,
                        (unsigned long long)(svc_clk.rtc_mono / scale),
                        g_port3_latch, g_port4_latch,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u);
            if (p29_terminal) {
                int committed = ctsi_fcch_epoch_commit(
                    now, g_bc->fcch_epoch_origin_qs);
                if (!committed &&
                    ctsi_fcch_origin_stale(g_bc->fcch_epoch_origin_qs,
                                           now.mono_cycles / scale)) {
                    /* The stored hunt-completion origin predates the
                     * capture schedule: the resident ran its SCH
                     * transaction after the +103-frame horizon, so the
                     * serving target lies in the past and the stored
                     * origin can never commit.  The transaction itself
                     * is the resident's live SCH-capture intent, so
                     * re-anchor the frame origin to the transaction
                     * time and retry once.  Live air phase still
                     * decides whether the capture lands in the burst. */
                    uint64_t fresh_qs = 0u;
                    if (ctsi_fcch_sweep_origin(now.mono_cycles / scale,
                                               1, &fresh_qs) &&
                        fresh_qs != g_bc->fcch_epoch_origin_qs) {
                        g_bc->fcch_epoch_origin_qs = fresh_qs;
                        committed = ctsi_fcch_epoch_commit(now, fresh_qs);
                    }
                    if (fcch_epoch_trace)
                        fprintf(stderr,
                                "[dsp54] CTSI-FCCH-REANCHOR now=%llu "
                                "fresh=%llu committed=%u p03=%04x p04=%04x\n",
                                (unsigned long long)(now.mono_cycles /
                                                     scale),
                                (unsigned long long)fresh_qs,
                                (unsigned)committed,
                                g_port3_latch, g_port4_latch);
                }
                if (committed) {
                    if (g_bc->ctsi_port0f_phasebank_selected ==
                            DSP54_CTSI_P0F_SELECTED_OFF)
                        g_bc->ctsi_port0f_phasebank_selected =
                            DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
                    /* Arm the immutable-air SCH capture mapping now; the
                     * later P03-close/P1-cause handshake commits its
                     * serving epoch. */
                    CobbaRfContractState alignment_before;
                    CobbaRfContractState alignment_after;
                    int alignment_before_valid =
                        dsp54_diag_rf_alignment_snapshot(&alignment_before);
                    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(svc_rf);
                    cobba_rf_align_sch(&cobba_owner2);
                    if (alignment_before_valid &&
                        dsp54_diag_rf_alignment_snapshot(&alignment_after))
                        dsp54_diag_rf_alignment_trace_emit(
                            "p29-align", g_host_cycle, svc_clk.dsp_steps,
                            svc_clk.rtc_mono, p03_old, g_port3_latch,
                            g_port4_latch, val,
                            svc_clk.rtc_mono / scale,
                            g_bc->fcch_epoch_origin_qs,
                            svc_rf->radio.legacy_rf_rx_window ? 56u : 0u,
                            &alignment_before, &alignment_after);
                    /* Fresh SCH-handoff lock (if acquired): surface the tuned carrier. */
                    cobba_meas_join_update(g_bc, svc_rf->handset.synth_arfcn);
                    g_bc->fcch_epoch_stage = FCCH_EPOCH_COMMITTED;
                    if (g_hot_env.ctsi_fcch_epoch_trace)
                        fprintf(stderr,
                                "[dsp54] CTSI-SCH-ARM edge=p29-terminal now=%llu "
                                "host=%llu p03=%04x p04=%04x\n",
                                (unsigned long long)(svc_clk.rtc_mono / scale),
                                (unsigned long long)svc_clk.rtc_mono,
                                g_port3_latch, g_port4_latch);
                }
            }
        }
    }
    /* P04 publishes one finite receive profile. Its value remains visible
     * throughout the P03-open transaction (and in snapshots taken mid-window),
     * then the P03 falling edge consumes it. The persistent 0032 operating
     * selection is retained separately from this timing latch. This is port-
     * latch lifecycle and does not depend on whether an RF fixture exists. */
    if (pa == 0x03u && (p03_old & 1u) && !(val & 1u)) {
        static unsigned p03_close_trace_n;
        if (!timed_output_selected && g_hot_env.ctsi_p03_close_trace && bc &&
            svc_clk.dsp_steps >= g_hot_env.ctsi_p03_close_trace_after &&
            p03_close_trace_n++ < g_hot_env.ctsi_p03_close_trace_max)
            fprintf(stderr,
                    "[dsp54] P03-CLOSE host=%llu p03=%04x->%04x "
                    "p04=%04x p0f=%04x/%04x bank=%u/%u "
                    "p29=sweep:%04x/image:%04x/capture:%04x\n",
                    (unsigned long long)svc_clk.rtc_mono, p03_old, val, p04_old,
                    g_bc->ctsi_port0f_active_value,
                    g_ctsi_port0f_last_write,
                    (unsigned)g_bc->ctsi_port0f_active_phasebank,
                    (unsigned)g_bc->ctsi_port0f_phasebank_selected,
                    g_bc->ctsi_p29_sweep_state,
                    g_bc->ctsi_p29_image_state,
                    g_bc->capture_p29_stage);
        g_port4_latch = 0u;
    }
    /* PA20/PA21 here are legacy I/O-port transactions, not the McBSP DXR
     * sample stream. In particular PA21 carries control/flush words around
     * PA27 RF transactions (0x0A00/0x0600), so admitting these writes to
     * PCMCAP polluted the output with thousands of 0/3072 artefacts. Keep
     * the bounded raw VOICE_TRACE observer, but let only the fixed-rate
     * held-DXR frame seam in c54x_tick() feed PCM. */
    if (pa == 0x21) dsp54_diag_voice_dac(svc_clk.rtc_mono, svc_clk.dsp_steps, val); /* raw control observer */
    /* The same p0E-adjustment vector later reads p13/p14/p15.  Preserve the
     * historical unmodelled behavior, but record the ROM's programmed trio
     * before assuming either latch or counter semantics for those ports. */
    if (pa >= 0x13u && pa <= 0x15u)
        ctsi_port1315_trace(now, 1, pa, val);
    /* Port 0x0E is a real CTSI programming surface.  A later channel-
     * configuration application path (which can consume an op=02-provided
     * value) writes it under INTM after combining channel timing with 4999;
     * the parser itself is a distinct earlier flow.  The current bridge
     * treats this only as a frame length.  Keep this bounded observer at the
     * write boundary so semantics can be recovered without changing either
     * clock. */
    if (pa == 0x0Eu) {
        if (frame_counter_selected)
            val &= 0x3fffu;
        g_ctsi_port0e_last_write = val;
        if (frame_counter_selected || pa09_topology) {
            Dsp54RfCounterStatus status;
            uint32_t counter_epoch = bc->rf_frame_counter.counter.epoch_generation;

            slottimer_lazy();
            status = dsp54_bridge_rf_counter_write_top(
                &bc->rf_frame_counter, val, svc_clk.rtc_mono);
            if (status == DSP54_RF_COUNTER_OK) {
                bc->slottimer_framelen = val;
            } else {
                dsp54_bridge_rf_counter_reject(
                    &bc->rf_frame_counter,
                    ctsi_counter_stamp(bc, svc_clk.rtc_mono),
                    DSP54_RF_COUNTER_OP_TOP, val, status);
            }
            if (frame_counter_selected)
                ctsi_frame_counter_schedule(
                    bc, svc_clk.rtc_mono, counter_policy,
                    DSP54_RF_COUNTER_OP_TOP, val, status);
            if (status == DSP54_RF_COUNTER_OK) {
                if (frame_counter_selected)
                    dsp54_bridge_timed_output_counter_reprogrammed(
                        bc, now, g_host_cycle);
                /* An unchanged TOP write preserves the PA09 block cadence. */
                if (pa09_scheduler &&
                    counter_epoch != bc->rf_frame_counter.counter.epoch_generation)
                    dsp54_bridge_pa09_probe_counter_reprogrammed(
                        bc, now, g_host_cycle);
            }
        }
        hot_env_lazy();
        if (rom4_legacy_timer &&
            g_hot_env.ctsi_port0e_shadow_reload && bc &&
            g_ctsi_trace_epoch_generation) {
            g_ctsi_port0e_shadow_pending = 1;
            g_ctsi_port0e_shadow_value = val;
            /* Edge 1 preserves the pending compare.  Edge 2 closes one full
             * cycle at the old reload and atomically activates the shadow. */
            g_ctsi_port0e_shadow_edges = 2u;
            ++g_ctsi_port0e_shadow_generation;
            fprintf(stderr,
                    "[dsp54] CTSI-P0E-SHADOW program gen=%u host=%llu "
                    "value=%04x active=%04x commit_after_edges=2\n",
                    g_ctsi_port0e_shadow_generation,
                    (unsigned long long)svc_clk.rtc_mono, val,
                    g_slottimer_framelen);
        }
        if (rom4_legacy_timer && g_hot_env.ctsi_port0e_model) {
            g_ctsi_port0e_anchor_host = bc ? svc_clk.rtc_mono : 0u;
            g_ctsi_port0e_anchor_value = val;
        }
        if (ctsi_epoch_candidate_enabled()) {
            g_ctsi_epoch.p0e_last = val;
            ctsi_epoch_log("p0e-write", now,
                           g_ctsi_epoch.ft_next_snapshot,
                           g_ctsi_epoch.ft_next_snapshot,
                           g_slottimer_deadline, g_slottimer_deadline, 0);
        }
        if (g_hot_env.ctsi_port0e_trace && g_ctsi_port0e_trace_n < 128u &&
            ctsi_trace_window_matches()) {
            Dsp54Status st;
            CobbaRfContractState rf;
            uint16_t mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
            uint16_t desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
            uint16_t idx = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FEu) : 0u;
            uint16_t limit = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FFu) : 0u;
            uint16_t state = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x195Bu) : 0u;
            uint16_t current = bc ? (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu) : 0u;
            uint16_t corr06d7 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06D7u) : 0u;
            uint16_t sample06e9 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06E9u) : 0u;
            uint16_t saved1977 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1977u) : 0u;
            uint16_t timing17ad = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x17ADu) : 0u;
            uint16_t sched1933 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1933u) : 0u;
            uint16_t event091f = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x091Fu) : 0u;
            uint32_t new_period = (uint32_t)val + 1u;
            uint64_t raw_qs = bc ? svc_clk.rtc_mono / 12u : 0u;
            uint16_t returned_p10 = ctsi_port10_return_value(now);
            uint32_t raw_phase = new_period
                               ? (uint32_t)(raw_qs % new_period) : 0u;
            uint32_t returned_phase = new_period
                                    ? (uint32_t)(returned_p10 % new_period) : 0u;
            uint32_t host_subtick = bc ? (uint32_t)(svc_clk.rtc_mono % 12u) : 0u;
            uint64_t deadline_remaining =
                (bc && g_slottimer_deadline > svc_clk.rtc_mono)
                ? g_slottimer_deadline - svc_clk.rtc_mono : 0u;
            memset(&st, 0, sizeof(st));
            memset(&rf, 0, sizeof(rf));
            if (g_dsp)
                dsp54_diag_status(g_dsp, &st);
            dsp54_diag_rf_contract_state(&rf);
            fprintf(stderr,
                    "[dsp54] CTSI-PORT0E-WR #%u rtc=%llu host=%llu dsp=%llu "
                    "pc=%04x val=%04x period=%u current10=%04x "
                    "returned10=%04x raw_phase=%u returned_phase=%u "
                    "host_subtick=%u old_framelen=%04x "
                    "corr06d7=%04x sample06e9=%04x saved1977=%04x "
                    "op0217ad=%04x sched1933=%04x event091f=%04x "
                    "p0f_last=%04x p0f_gen=%llu p0f_armed=%u "
                    "deadline=%llu deadline_remaining=%llu "
                    "deadline_subtick=%u frame_deadline=%llu "
                    "frame_remaining=%llu frame_subtick=%u "
                    "mode=%04x desc=%04x idx=%04x "
                    "limit=%04x 195b=%04x air=%u/%u/%c master_qs=%llu "
                    "imr=%04x ifr=%04x st1=%04x st_ifr_known=%04x\n",
                    ++g_ctsi_port0e_trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    st.pc, val, (unsigned)new_period, current, returned_p10,
                    (unsigned)raw_phase, (unsigned)returned_phase,
                    (unsigned)host_subtick, g_slottimer_framelen,
                    corr06d7, sample06e9, saved1977, timing17ad,
                    sched1933, event091f,
                    g_ctsi_port0f_last_write,
                    (unsigned long long)g_ctsi_port0f_generation,
                    (unsigned)(g_slottimer_deadline != 0),
                    (unsigned long long)g_slottimer_deadline,
                    (unsigned long long)deadline_remaining,
                    (unsigned)(g_slottimer_deadline % 12u),
                    (unsigned long long)g_ctsi_epoch.ft_next_snapshot,
                    (unsigned long long)((bc &&
                        g_ctsi_epoch.ft_next_snapshot > svc_clk.rtc_mono)
                        ? g_ctsi_epoch.ft_next_snapshot - svc_clk.rtc_mono : 0u),
                    (unsigned)(g_ctsi_epoch.ft_next_snapshot % 12u),
                    mode, desc, idx, limit, state,
                    rf.frame, rf.pos, rf.burst ? rf.burst : '-',
                    (unsigned long long)rf.master_qs,
                    st.imr, st.ifr, st.st1, st.ifr_known);
        }
    }
    /* Port 0x12 is write-only in the resident image and is currently
     * unmodelled.  It is nevertheless programmed by the timer helpers that
     * also sample port 0x10 and arm port 0x0F (including the 0x01FF phase
     * write at 0x69ED).  Keep a bounded, read-only join so its timing role can
     * be established before assigning it latch/target semantics. */
    if (pa == 0x12u) {
        hot_env_lazy();
        if (g_hot_env.ctsi_port12_trace && g_ctsi_port12_trace_n < 256u &&
            g_dsp) {
            Dsp54Status st;
            CobbaRfContractState rf;
            uint16_t mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
            uint16_t desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
            uint16_t idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
            uint16_t limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
            uint16_t state = dsp54_diag_data_peek(g_dsp, 0x195Bu);
            uint16_t raw_p10 = bc ? (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu)
                                 : 0u;
            memset(&st, 0, sizeof(st));
            dsp54_diag_status(g_dsp, &st);
            dsp54_diag_rf_contract_state(&rf);
            fprintf(stderr,
                    "[dsp54] CTSI-PORT12-WR #%u rtc=%llu host=%llu "
                    "dsp=%llu pc=%04x val=%04x mode=%04x desc=%04x "
                    "idx=%04x/%04x state=%04x local=%04x/%04x/%04x/%04x "
                    "p0e=%04x p0f=%04x p0f_gen=%llu deadline=%llu qs=%u "
                    "p10raw=%04x ifr=%04x imr=%04x st1=%04x air=%u/t3=%u/pos=%u/%c "
                    "master_qs=%llu emit_qs=%llu lock=%u st_ifr_known=%04x\n",
                    ++g_ctsi_port12_trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    st.pc, val, mode, desc, idx, limit, state,
                    dsp54_diag_data_peek(g_dsp, 0x0913u),
                    dsp54_diag_data_peek(g_dsp, 0x0914u),
                    dsp54_diag_data_peek(g_dsp, 0x0915u),
                    dsp54_diag_data_peek(g_dsp, 0x0916u),
                    g_ctsi_port0e_last_write, g_ctsi_port0f_last_write,
                    (unsigned long long)g_ctsi_port0f_generation,
                    (unsigned long long)g_slottimer_deadline,
                    (unsigned)g_slottimer_qs, raw_p10, st.ifr, st.imr,
                    st.st1, rf.frame, rf.frame % 51u, rf.pos,
                    rf.burst ? rf.burst : '-',
                    (unsigned long long)rf.master_qs,
                    (unsigned long long)rf.emitted_qs, rf.bts_locked, st.ifr_known);
        }
    }
    /* The port-0F observer runs before the optional bridge timer model.  It is
     * intentionally a write-boundary ledger, not a peripheral behavior: the
     * ROM may write a new compare while an older deadline is still pending,
    * and that ordering is the distinction we need to preserve. */
    if (pa == 0x0Fu) {
        dsp54_rach_tx_p0f_observe(
            g_bc, val, (bc ? svc_clk.rtc_mono : g_host_cycle));
        g_ctsi_port0f_last_write = val;
        g_ctsi_port0f_generation++;
        if (frame_counter_selected) {
            slottimer_lazy();
            dsp54_bridge_rf_counter_write_compare(&bc->rf_frame_counter,
                                                   val);
            bc->ctsi_port0f_active_value = val;
            ctsi_frame_counter_schedule(
                bc, svc_clk.rtc_mono, counter_policy,
                DSP54_RF_COUNTER_OP_COMPARE, val, DSP54_RF_COUNTER_OK);
        }
        hot_env_lazy();
        /* The terminal-defer discriminator parks exactly one event-table
         * 15000 write.  Any later ROM programming write owns the compare
         * again and releases the private parked state.  This is deliberately
         * independent of mode-10 and does not edit the ROM cursor/limit. */
        if (rom4_legacy_timer && g_ctsi_terminal_deferred &&
            !(val == 0x3A98u && g_dsp && dsp54_diag_pc() == 0x25F7u)) {
            if (g_ctsi_terminal_replace_n++ < 32u)
                fprintf(stderr,
                        "[dsp54] CTSI-TERMINAL-DEFER replace host=%llu "
                        "old_host=%llu old_qs=15000 new=%04x pc=%04x "
                        "mode=%04x desc=%04x\n",
                        (unsigned long long)g_host_cycle,
                        (unsigned long long)g_ctsi_terminal_deferred_host,
                        val, g_dsp ? dsp54_diag_pc() : 0u,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u);
            g_ctsi_terminal_deferred = 0;
        }
        if (ctsi_epoch_candidate_enabled()) {
            g_ctsi_epoch.p0f_generation++;
            g_ctsi_epoch.p0f_last = val;
            g_ctsi_epoch.p0f_armed = 0;
        }
        if (g_hot_env.ctsi_port0f_trace) {
            CobbaRfContractState port0f_rf;
            int post_lock = 0;
            dsp54_diag_rf_contract_state(&port0f_rf);
            /* Reuse the read-only CTSI window as a quota-preserving filter.
             * A post-lock trace otherwise spends all 512 records thousands
             * of frames before a dedicated-channel handoff. */
            if (g_hot_env.ctsi_int2_window_on &&
                (!port0f_rf.bts_locked ||
                 port0f_rf.frame < g_hot_env.ctsi_int2_window_lo ||
                 port0f_rf.frame > g_hot_env.ctsi_int2_window_hi))
                goto port0f_trace_done;
            post_lock = port0f_rf.bts_locked != 0;
            /* Preserve a small boot prefix, then give the post-SCH lifecycle
             * its own quota; otherwise the idle 15000/0 arm churn consumes
             * the observer before the descriptor-0040 boundary. */
            /* Optional gated prelock window: AFTER/MAX in DSP steps.
             * Without MAX the legacy 64-record boot prefix applies. */
            unsigned *trace_n = post_lock ? &g_ctsi_port0f_trace_n
                                          : &g_ctsi_port0f_prelock_n;
            unsigned trace_cap = post_lock ? 512u : 64u;
            {
                static int p0f_trace_after_init;
                static uint64_t p0f_trace_after;
                static unsigned p0f_trace_max;
                if (!p0f_trace_after_init) {
                    const char *a = getenv("DSP54_CTSI_PORT0FTRACE_AFTER");
                    const char *m = getenv("DSP54_CTSI_PORT0FTRACE_MAX");
                    p0f_trace_after_init = 1;
                    if (a && *a)
                        p0f_trace_after = strtoull(a, NULL, 0);
                    if (m && *m) {
                        unsigned long n = strtoul(m, NULL, 0);
                        if (n >= 1u && n <= 100000u)
                            p0f_trace_max = (unsigned)n;
                    }
                }
                if (!post_lock && p0f_trace_max) {
                    if (svc_clk.dsp_steps < p0f_trace_after)
                        goto port0f_trace_done;
                    trace_cap = p0f_trace_max;
                }
            }
            if (*trace_n >= trace_cap)
                goto port0f_trace_done;
            uint16_t mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
            uint16_t desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
            uint16_t idx = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FEu) : 0u;
            uint16_t limit = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FFu) : 0u;
            uint16_t state = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x195Bu) : 0u;
            uint16_t cb = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Eu) : 0u;
            uint16_t saved = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1977u) : 0u;
            uint16_t p1 = g_dsp ? dsp54_hpi_read(g_dsp, g_port1_addr) : 0u;
            uint16_t current = (bc != NULL)
                             ? (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu)
                             : 0u;
            uint16_t corr06d7 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06D7u) : 0u;
            uint16_t sample06e9 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06E9u) : 0u;
            uint16_t timing17ad = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x17ADu) : 0u;
            uint16_t sched1933 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1933u) : 0u;
            uint16_t event091f = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x091Fu) : 0u;
            fprintf(stderr,
                    "[dsp54] CTSI-PORT0F-WR #%u rtc=%llu host=%llu dsp=%llu "
                    "pc=%04x val=%04x current10=%04x old_deadline=%llu "
                    "corr06d7=%04x sample06e9=%04x saved1977=%04x "
                    "op0217ad=%04x sched1933=%04x event091f=%04x "
                    "mode=%04x desc=%04x idx=%04x limit=%04x 195b=%04x "
                    "194e=%04x saved=%04x p1=%04x\n",
                    ++*trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    g_dsp ? dsp54_diag_pc() : 0u, val, current,
                    (unsigned long long)(frame_counter_selected
                        ? ctsi_candidate_p0f_old_deadline
                        : g_slottimer_deadline),
                    corr06d7, sample06e9, saved, timing17ad,
                    sched1933, event091f,
                    mode, desc, idx, limit, state, cb, saved, p1);
        }
port0f_trace_done:;
    }
    // CTSI slot timer (see the DSP54_SLOTTIMER block): pa15 = one-shot countdown in
    // quarter-symbol ticks -> host-cmd request bit3 at expiry. val=0 observed at the
    // frame-wait's own arm (0x4088) = expire on the next tick. pa14 = frame length
    // (written 4999 once at init); latched for inspection only.
    { slottimer_lazy();
      if (rom4_legacy_timer && g_slottimer && pa == 0x0F) {
          uint64_t ticks = val ? (uint64_t)val : 1u;
          uint64_t old_deadline = g_slottimer_deadline;
          int script_mode_active = 0;
          int frameabs_mode_active = 0;
          int frameabs_model = 0;
          int epoch_compare_model = 0;
          int phasebank_model = 0;
          int negative_preload_model = 0;
          int persistent_model = 0;
          int unified_model = 0;
          int unified_suppress = 0;
          uint32_t unified_phase_qs = 0;
          uint64_t persistent_target_qs = 0;
          uint32_t persistent_period_qs = 0;
          uint16_t persistent_phase_qs = 0;
          int script_step_kind = 0; /* 1=new script, 2=monotone delta, 3=zero */
          int script_terminal_active = 0;
          uint16_t script_prev_before = g_ctsi_port0f_script_prev;
          int unified_mode_active = 0;
          int terminal_defer = 0;
          int shadow_program = 0;
          /* New assignment = new transaction: retire the previous
           * transaction's P0F bank before any compare model below
           * reads it.  Fires once per assignment generation; idle and
           * same-transaction programs are untouched.  A new generation
           * on the same cell preserves the still-air-true serving bank
           * instead of releasing it.
           * Bank continuity (single CTSI counter): real HW keeps ONE
           * continuous counter across assignments — the air grid does
           * not reset.  Whenever this retire observed a valid retained
           * P0F bank, the visible counter is rebased FROM the retained
           * phase first, so the P0F compare phase never jumps and the
           * ROM/DSP-visible counter never shows a transient-diverged
           * phase.  Narrow: only when the visible counter shares the
           * retained 5000-qs lattice; era-1 (no retained bank) and
           * other terminals pass through unchanged. */
          {
              int cont_valid_before = g_bc &&
                  g_bc->ctsi_p0f_phasebank.valid ? 1 : 0;
              uint32_t cont_phase_before = 0u;

              if (g_bc && cont_valid_before)
                  cont_phase_before = dsp54_ctsi_p0f_phasebank_value(
                      g_bc, now);
              {
                  const GsmBtsRxAssignment *ra = svc_rf
                      ? &svc_rf->radio.rx_assignment : NULL;

                  dsp54_ctsi_p0f_retire_for_assignment(
                      g_bc,
                      (unsigned)(ra ? ra->valid : 0u),
                      (uint32_t)(ra ? ra->generation : 0u),
                      (uint16_t)(ra ? ra->arfcn : 0u),
                      (uint8_t)(ra ? ra->bsic : 0u));
              }
              if (cont_valid_before && g_bc &&
                  !g_bc->ctsi_p0f_phasebank.valid &&
                  g_bc->counter.valid && g_bc->counter.period == 5000u) {
                  g_bc->counter.count = cont_phase_before % 5000u;
                  g_bc->counter.tick_cycle =
                      g_bc->ctsi_p0f_phasebank.tick_cycle;
              }
          }
          if (g_hot_env.ctsi_unified && g_ctsi_epoch.unified_valid && g_dsp &&
              dsp54_diag_rf_bts_timeline() && g_ctsi_trace_epoch_generation) {
              CobbaRfContractState unified_rf;
              uint16_t unified_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              dsp54_diag_rf_contract_state(&unified_rf);
              unified_mode_active = unified_rf.bts_locked &&
                                    (unified_mode == 2u || unified_mode == 10u);
          }
          if (g_hot_env.ctsi_port0f_script ||
              g_hot_env.ctsi_port0f_script_terminal ||
              g_hot_env.ctsi_shared_phase) {
              CobbaRfContractState script_rf;
              uint16_t script_mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
              uint16_t script_desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
              dsp54_diag_rf_contract_state(&script_rf);
              /* This is intentionally narrower than the timer model: only a
               * locked, independently-clocked BTS and the serving BCCH
                * descriptor may consume the event-script candidate. */
              script_mode_active = script_rf.bts_locked &&
                                   (script_mode == 2u || script_mode == 10u) &&
                                   script_desc == 0x0050u;
              /* The ROM clears descriptor 0x0050 before the event handler
               * walks the next compare words.  The shared-epoch probe must
               * follow that real lifecycle; otherwise the terminal 0x3A98
               * write silently falls back to the old relative one-shot at
               * exactly the boundary under test. */
              if (g_hot_env.ctsi_shared_phase &&
                  script_rf.bts_locked && g_ctsi_trace_epoch_generation &&
                  (script_mode == 2u || script_mode == 10u))
                  script_mode_active = 1;
              if (!script_mode_active) {
                  g_ctsi_port0f_script_prev = 0;
                  g_ctsi_port0f_script_valid = 0;
              }
          }
          /* The 15000 event-table write is the one ownership edge under test:
           * it is issued by the serving receive callback at 0x25F7 while the
           * callback still owns the DSP.  Park only that compare, leaving all
           * ROM-visible state and all other p0F writes on the normal path. */
          if (g_hot_env.ctsi_terminal_defer && val == 0x3A98u && g_dsp &&
              dsp54_diag_pc() == 0x25F7u &&
              dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x000Au &&
              dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
              !g_ctsi_terminal_deferred)
              terminal_defer = 1;
          /* Shadow/commit discriminator.  A ROM 0x994F write is retained as
           * an inactive compare until the next handset-local frame boundary.
           * The active compare remains untouched in the meantime.  This is
           * intentionally narrower than a general timer interpretation: it
           * only tests whether channel-install programming is committed as a
           * banked transaction after the write, with no ROM/RAM/BTS edits. */
          if (g_hot_env.ctsi_shadow_commit && g_dsp &&
              g_ctsi_trace_epoch_generation &&
              dsp54_diag_rf_bts_timeline() && dsp54_diag_pc() == 0x994Fu) {
              uint16_t shadow_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              if (shadow_mode == 2u || shadow_mode == 10u) {
                  g_ctsi_shadow_pending = 1;
                  g_ctsi_shadow_value = val;
                  g_ctsi_shadow_program_generation =
                      g_ctsi_port0f_generation;
                  g_ctsi_shadow_program_epoch =
                      g_ctsi_trace_epoch_generation;
                  g_ctsi_shadow_program_host = svc_clk.rtc_mono;
                  ++g_ctsi_shadow_bank_generation;
                  ++g_ctsi_shadow_program_n;
                  shadow_program = 1;
                  fprintf(stderr,
                          "[dsp54] CTSI-SHADOW program #%u host=%llu "
                          "p0f_gen=%llu shadow_gen=%llu epoch=%llu "
                          "value=%04x old_deadline=%llu mode=%04x desc=%04x "
                          "commit=next-frame active_unchanged=1\n",
                          g_ctsi_shadow_program_n,
                          (unsigned long long)svc_clk.rtc_mono,
                          (unsigned long long)g_ctsi_shadow_program_generation,
                          (unsigned long long)g_ctsi_shadow_bank_generation,
                          (unsigned long long)g_ctsi_shadow_program_epoch,
                          val, (unsigned long long)old_deadline,
                          shadow_mode, dsp54_diag_data_peek(g_dsp, 0x194Cu));
              }
          }
          // Pace in svc_clk.rtc_mono (the emulated 13MHz hardware clock) — the same domain the
          // COBBA frame clock uses; dsp_steps is an instruction counter and g_host_cycle's
          // advance is backend-dependent, both drift against real time.
          uint64_t arm_base = svc_clk.rtc_mono;
          int phase_preserve = g_hot_env.ctsi_port0f_phased;
          if (!phase_preserve && g_hot_env.ctsi_port0f_phased_postsch &&
              dsp54_diag_rf_bts_timeline()) {
              CobbaRfContractState phase_rf;
              dsp54_diag_rf_contract_state(&phase_rf);
              phase_preserve = phase_rf.bts_locked != 0;
          }
           if (phase_preserve && old_deadline > arm_base &&
               !g_hot_env.ctsi_rearm_writebase)
               arm_base = old_deadline;
           if (g_hot_env.ctsi_mode4_terminal_anchor && g_dsp &&
               dsp54_diag_rf_bts_timeline() &&
               dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0004u &&
               dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0000u) {
               const uint64_t period = 15000u *
                   (uint64_t)(g_slottimer_scale > 0 ? g_slottimer_scale : 12);
               if (val == 0x3A98u) {
                   /* Anchor the first terminal to this real CTSI sample, then
                    * advance by exactly 3*5000 qs on every later terminal.
                    * If the ROM write arrives early, do not move the cadence
                    * backward to the write timestamp. */
                   if (!g_ctsi_mode4_terminal_target ||
                       !g_ctsi_mode4_terminal_last_write ||
                       g_ctsi_mode4_terminal_last_write > svc_clk.rtc_mono ||
                       svc_clk.rtc_mono > g_ctsi_mode4_terminal_last_write +
                           2u * period)
                       g_ctsi_mode4_terminal_target = svc_clk.rtc_mono + period;
                   else {
                       while (g_ctsi_mode4_terminal_target <= svc_clk.rtc_mono)
                           g_ctsi_mode4_terminal_target += period;
                       g_ctsi_mode4_terminal_target += period;
                   }
                   uint64_t remaining = g_ctsi_mode4_terminal_target -
                                        svc_clk.rtc_mono;
                   ticks = (remaining + (uint64_t)g_slottimer_scale - 1u) /
                           (uint64_t)g_slottimer_scale;
                   arm_base = g_ctsi_mode4_terminal_target -
                              ticks * (uint64_t)g_slottimer_scale;
                   g_ctsi_mode4_terminal_last_write = svc_clk.rtc_mono;
                   if (g_ctsi_mode4_terminal_anchor_n++ < 64u)
                       fprintf(stderr,
                               "[dsp54] CTSI-MODE4-TERMINAL-ANCHOR #%u "
                               "rtc=%llu target=%llu remaining_qs=%u "
                               "old=%llu mode=0004 desc=0000\n",
                               g_ctsi_mode4_terminal_anchor_n,
                               (unsigned long long)svc_clk.rtc_mono,
                               (unsigned long long)
                                   g_ctsi_mode4_terminal_target,
                               (unsigned)ticks,
                               (unsigned long long)old_deadline);
               }
           } else if (g_hot_env.ctsi_mode4_terminal_anchor) {
               g_ctsi_mode4_terminal_target = 0;
           }
          if (script_mode_active) {
              /* In this opt-in interpretation, increasing ROM values are
               * positions in the current event script.  A decrease starts a
               * new script (e.g. terminal 15000 -> initial 4210), so it is
               * loaded as a fresh relative interval.  Acquisition remains on
               * the historical relative one-shot because this branch is
               * gated by the post-SCH serving descriptor above. */
              script_terminal_active =
                  (g_hot_env.ctsi_port0f_script_terminal ||
                   g_hot_env.ctsi_shared_phase) && val == 0x3A98u;
          if (script_terminal_active) {
              /* The shared-phase discriminator retires the long relative
               * wait, but still presents the terminal handler as a real
               * compare edge.  A one-tick edge preserves ROM dispatch and
               * lets the next event-bank write establish the following
               * phase; the older terminal-only probe remains a true
               * disable for comparison. */
              ticks = g_hot_env.ctsi_shared_phase ? 1u : 0u;
              script_step_kind = 4; /* terminal/disabled compare */
              } else if (!val) {
                  ticks = 1u;
                  script_step_kind = 3;
                  g_ctsi_port0f_script_prev = 0;
                  g_ctsi_port0f_script_valid = 0;
              } else if (!g_ctsi_port0f_script_valid ||
                         val <= g_ctsi_port0f_script_prev) {
                  ticks = (uint64_t)val;
                  script_step_kind = 1;
                  g_ctsi_port0f_script_seq++;
                  g_ctsi_port0f_script_prev = val;
                  g_ctsi_port0f_script_valid = 1;
              } else {
                  ticks = (uint64_t)val - g_ctsi_port0f_script_prev;
                  script_step_kind = 2;
                  g_ctsi_port0f_script_prev = val;
                  g_ctsi_port0f_script_valid = 1;
              }
          }
          if (unified_mode_active) {
              /* A single local CTSI epoch is the only clock under test here.
               * Active words are forward phase positions in a 5000-qs frame;
               * the legacy unified probe represented the terminal 15000 write
               * as one explicit edge and suppressed adjacent DROM words.  The
               * raw-events discriminator keeps those ROM values observable:
               * 15000 remains a real relative terminal/idle compare and the
               * adjacent words use the ordinary compare path. */
              const uint32_t period_qs = 5000u;
              int64_t local_qs = ctsi_shared_counter_enabled()
                               ? ctsi_shared_local_qs(now)
                               : (int64_t)(svc_clk.rtc_mono /
                                           (uint64_t)g_slottimer_scale) +
                                 g_ctsi_epoch.phase_bias_qs;
              if (ctsi_unified_active_word(val, &unified_phase_qs)) {
                  int64_t target_qs;
                  if (!g_ctsi_epoch.p0f_target_valid ||
                      g_ctsi_epoch.p0f_target_period_qs != period_qs) {
                      int64_t cycle = local_qs >= 0
                                    ? local_qs / (int64_t)period_qs
                                    : -(((-local_qs) + period_qs - 1u) /
                                       (int64_t)period_qs);
                      target_qs = cycle * (int64_t)period_qs +
                                  (int64_t)unified_phase_qs;
                  } else {
                      uint32_t previous_phase =
                          g_ctsi_epoch.p0f_target_phase_qs % period_qs;
                      uint32_t delta_phase =
                          (unified_phase_qs + period_qs - previous_phase) %
                          period_qs;
                      if (!delta_phase)
                          delta_phase = period_qs;
                      target_qs = (int64_t)g_ctsi_epoch.p0f_target_qs +
                                  (int64_t)delta_phase;
                  }
                  while (target_qs <= local_qs)
                      target_qs += period_qs;
                  g_ctsi_epoch.p0f_target_qs = (uint64_t)target_qs;
                  g_ctsi_epoch.p0f_target_period_qs = period_qs;
                  g_ctsi_epoch.p0f_target_phase_qs =
                      (uint16_t)unified_phase_qs;
                  g_ctsi_epoch.p0f_target_valid = 1;
                  ticks = (uint64_t)(target_qs - local_qs);
                  if (!ticks)
                      ticks = 1u;
                  arm_base = svc_clk.rtc_mono;
                  unified_model = 1;
                  g_ctsi_epoch.unified_terminal_edge = 0;
                  g_ctsi_epoch.unified_suppress_stale = 0;
              } else if (val == 0x3A98u) {
                  g_ctsi_epoch.p0f_target_valid = 0;
                  ticks = g_hot_env.ctsi_shared_counter_terminal
                        ? 1u
                        : (g_hot_env.ctsi_shared_counter
                        ? (uint64_t)val
                        : (g_hot_env.ctsi_unified_raw_events
                           ? (uint64_t)val : 1u));
                  arm_base = svc_clk.rtc_mono;
                  unified_model = 1;
                  g_ctsi_epoch.unified_terminal_edge = 1;
                  g_ctsi_epoch.unified_suppress_stale = 0;
              } else if ((uint32_t)val > period_qs) {
                  if (g_hot_env.ctsi_unified_raw_events) {
                      /* Preserve the ROM's full event-walker lifecycle.  The
                       * words beyond B00E are not phase targets, but neither
                       * may the bridge suppress their programmed compare. */
                      g_ctsi_epoch.p0f_target_valid = 0;
                      g_ctsi_epoch.unified_terminal_edge = 0;
                      g_ctsi_epoch.unified_suppress_stale = 0;
                  } else {
                      /* 0x3986/0x3A09/... are the words immediately following
                       * DROM[0xB00E].  They are the older probe's stale-bank
                       * boundary, not valid event phases. */
                      ticks = 0;
                      unified_suppress = 1;
                      g_ctsi_epoch.p0f_target_valid = 0;
                      g_ctsi_epoch.unified_terminal_edge = 0;
                      g_ctsi_epoch.unified_suppress_stale = 1;
                  }
              }
          }
          if (g_hot_env.ctsi_port0f_absolute && !script_terminal_active) {
              /* Candidate CTSI compare-bank semantics: port 0x10 is a
               * free-running modulo-16-bit quarter-symbol count and port 0x0F
               * selects the next matching counter value.  A zero delta is
               * treated as one tick for the diagnostic run; the ROM's explicit
               * zero write remains a separate one-shot acknowledgement case in
               * the default model. */
              uint16_t now_count = (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu);
              uint16_t target_count = val;
              uint16_t compare_delta = (uint16_t)(target_count - now_count);
              ticks = compare_delta ? (uint64_t)compare_delta : 1u;
              arm_base = svc_clk.rtc_mono;
          }
          if (g_hot_env.ctsi_port0f_epoch_absolute &&
              !g_hot_env.ctsi_port0f_absolute && !script_terminal_active &&
              val && g_dsp && dsp54_diag_rf_bts_timeline() &&
              g_ctsi_trace_epoch_generation) {
              CobbaRfContractState epoch_abs_rf;
              uint16_t epoch_abs_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              dsp54_diag_rf_contract_state(&epoch_abs_rf);
              /* This is a post-SCH counter-domain discriminator only.  The
               * counter is the SCH-rebased local epoch exposed by the
               * existing port-0x10 observer; port-0x0F is a modulo-16-bit
               * compare target.  FCCH/SCH acquisition remains on the
               * historical relative executor, and no ROM/RAM or BTS state is
               * changed by this candidate. */
              if (epoch_abs_rf.bts_locked &&
                  (epoch_abs_mode == 2u || epoch_abs_mode == 10u)) {
                  uint16_t now_count = ctsi_epoch_port10(now);
                  uint16_t target_count = val;
                  uint16_t compare_delta = (uint16_t)(target_count -
                                                       now_count);
                  ticks = compare_delta ? (uint64_t)compare_delta : 1u;
                  arm_base = svc_clk.rtc_mono;
                  epoch_compare_model = 1;
              }
          }
          if (g_hot_env.ctsi_port0f_frameabs && !script_terminal_active &&
              val && g_dsp) {
              CobbaRfContractState frameabs_rf;
              uint16_t frameabs_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              uint16_t frameabs_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
              dsp54_diag_rf_contract_state(&frameabs_rf);
              frameabs_mode_active = frameabs_rf.bts_locked &&
                                     (frameabs_mode == 2u || frameabs_mode == 10u) &&
                                     frameabs_desc == 0x0050u;
              if (frameabs_mode_active) {
                  uint32_t period_qs = g_slottimer_framelen
                                     ? (uint32_t)g_slottimer_framelen + 1u
                                     : 5000u;
                  /* Only values that fit the programmed frame epoch are
                   * interpreted as phase targets.  The 15000 terminal/idle
                   * value and any out-of-range table reads retain the
                   * historical relative behavior for this discriminator. */
                  if ((uint32_t)val < period_qs) {
                      uint64_t now_qs = g_slottimer_scale > 0
                                      ? svc_clk.rtc_mono / (uint64_t)g_slottimer_scale
                                      : svc_clk.rtc_mono / 12u;
                      uint32_t phase_qs = (uint32_t)(now_qs % period_qs);
                      uint32_t target_qs = (uint32_t)val;
                      uint32_t delta_qs = (target_qs + period_qs - phase_qs) %
                                          period_qs;
                      if (!delta_qs)
                          delta_qs = period_qs;
                      ticks = delta_qs;
                      arm_base = svc_clk.rtc_mono;
                      frameabs_model = 1;
                  }
              }
          }
          if (g_hot_env.ctsi_port0f_phasebank && !script_terminal_active &&
              !g_hot_env.ctsi_port0f_absolute &&
              !g_hot_env.ctsi_port0f_frameabs && val &&
              g_hot_env.ctsi_counter_block &&
              g_ctsi_counter_block.valid &&
              g_bc->ctsi_port0f_phasebank_selected) {
              /* A complete external P29 receive transaction selects the P10
               * compare bank.  The seven exact values are the only words
               * consumed here;
               * resident PC, mode, descriptor, private DARAM and the BTS
               * cursor are observation-only. */
              int active_word = val == 0x1072u || val == 0x01F4u ||
                                val == 0x03E8u || val == 0x0612u ||
                                val == 0x09C4u || val == 0x0BB8u ||
                                val == 0x0ED8u;
              if (active_word) {
                  uint32_t period_qs;
                  int64_t phase;
                  uint32_t target_qs = val == 0x1072u ? 4210u : val;
                  uint32_t phase_qs;
                  uint32_t delta_qs;
                  int retained_p0f_bank = 0;
                  if (g_hot_env.ctsi_counter_block &&
                      g_ctsi_counter_block.valid) {
                      /* P0F owns the seven-event GSM-frame bank.  P0E may
                       * temporarily change the independently visible P10
                       * terminal, but it does not change this bank's 0..4999
                       * phase lattice.  Folding P0F through the live P0E
                       * period delayed the release bookend by exactly
                       * (0x249f - 0x1388) quarter-symbols and skipped the
                       * first post-release BCCH frame. */
                      period_qs = 5000u;
                      if (g_hot_env.ctsi_counter_p0f_snapshot &&
                          g_ctsi_port10_latch_valid && bc &&
                          svc_clk.rtc_mono >= g_ctsi_port10_latched_rtc &&
                          svc_clk.rtc_mono - g_ctsi_port10_latched_rtc <
                              (uint64_t)(g_slottimer_scale > 0
                                             ? g_slottimer_scale : 12)) {
                          phase = (int64_t)g_ctsi_port10_latched_value;
                          if (g_hot_env.ctsi_port10_trace &&
                              g_ctsi_port10_trace_n < 160u)
                              fprintf(stderr,
                                      "[dsp54] CTSI-P0F-SNAPSHOT pc=%04x "
                                      "read_rtc=%llu write_rtc=%llu "
                                      "phase=%u\n",
                                      dsp54_diag_pc(),
                                      (unsigned long long)
                                          g_ctsi_port10_latched_rtc,
                                      (unsigned long long)svc_clk.rtc_mono,
                                      (unsigned)g_ctsi_port10_latched_value);
                      } else {
                          (void)dsp54_ctsi_counter_value(
                              g_bc, now);
                          if (dsp54_ctsi_p0f_phasebank_owns_compare(g_bc) &&
                              !g_hot_env.ctsi_p0f_retained_bank_disable) {
                              phase = dsp54_ctsi_p0f_compare_phase(
                                  g_bc, now, (uint16_t)target_qs, &retained_p0f_bank);
                          } else {
                              /* Until the exact serving-bank install
                               * transaction occurs, preserve the historical
                               * visible-counter compare. */
                              phase = (int64_t)g_ctsi_counter_block.count;
                          }
                      }
                  } else {
                      int64_t local_qs;
                      period_qs = g_slottimer_framelen
                                ? (uint32_t)g_slottimer_framelen + 1u
                                : 5000u;
                      local_qs = (int64_t)(svc_clk.rtc_mono /
                                           (uint64_t)g_slottimer_scale) +
                                 g_ctsi_epoch.phase_bias_qs;
                      phase = local_qs % (int64_t)period_qs;
                  }
                  if (phase < 0)
                      phase += period_qs;
                  phase_qs = (uint32_t)phase;
                  if (retained_p0f_bank) {
                      phase_qs %= period_qs;
                      delta_qs = dsp54_ctsi_p0f_phase_delta(
                          phase_qs, (uint16_t)target_qs);
                  } else {
                      /* Before the install-boundary transaction creates the
                       * retained bank, preserve the established acquisition
                       * comparator byte-for-byte, including its visible P0E
                       * domain. */
                      delta_qs = (target_qs + period_qs - phase_qs) %
                                 period_qs;
                      if (!delta_qs)
                          delta_qs = period_qs;
                  }
                  ticks = delta_qs;
                  /* P0F is a comparator on the already-running selected CTSI
                   * bank. Programming it must not restart the quarter-symbol
                   * sub-tick at the DSP port-write cycle. Both counter paths
                   * were advanced to their most recent physical edge above;
                   * schedule from the owner of the phase used here. */
                  arm_base = g_hot_env.ctsi_counter_block &&
                             g_ctsi_counter_block.valid
                           ? (retained_p0f_bank
                              ? g_bc->ctsi_p0f_phasebank.tick_cycle
                              : g_ctsi_counter_block.tick_cycle)
                           : svc_clk.rtc_mono;
                  /* This tag classifies the seven-word P0F event family and
                   * its completion semantics; it is deliberately distinct
                   * from retained_p0f_bank, which records the phase source.
                   * Before initial installation, the visible P10 counter
                   * supplies phase but an 0ED8 expiry is still the same
                   * receiver-completion event. */
                  phasebank_model = 1;
              }
          }
          if (g_hot_env.ctsi_port0f_negative_preload &&
              !script_terminal_active && val >= 0x8000u &&
              g_ctsi_trace_epoch_generation) {
              /* A negative P0F word is a signed preload of the physical
               * 16-bit counter: -N reaches wrap after N ticks. The port value
               * itself supplies the complete interpretation; PC/mode are not
               * hardware inputs. Positive script words retain their existing
               * compare path. */
              ticks = (uint16_t)(0u - val);
              if (!ticks)
                  ticks = 1u;
              arm_base = svc_clk.rtc_mono;
              negative_preload_model = 1;
          }
          if (g_hot_env.ctsi_port0f_phasebank_full &&
              !script_terminal_active &&
              !g_hot_env.ctsi_port0f_absolute &&
              !g_hot_env.ctsi_port0f_frameabs && val && g_dsp &&
              dsp54_diag_rf_bts_timeline() && g_ctsi_trace_epoch_generation) {
              uint16_t phase_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              if (phase_mode == 2u || phase_mode == 10u) {
                  uint32_t period_qs = g_slottimer_framelen
                                     ? (uint32_t)g_slottimer_framelen + 1u
                                     : 5000u;
                  int64_t local_qs = (int64_t)(svc_clk.rtc_mono /
                                               (uint64_t)g_slottimer_scale) +
                                     g_ctsi_epoch.phase_bias_qs;
                  int64_t phase = local_qs % (int64_t)period_qs;
                  uint32_t phase_qs;
                  uint32_t target_qs = (uint32_t)val % period_qs;
                  uint32_t delta_qs;
                  if (phase < 0)
                      phase += period_qs;
                  phase_qs = (uint32_t)phase;
                  delta_qs = (target_qs + period_qs - phase_qs) % period_qs;
                  if (!delta_qs)
                      delta_qs = period_qs;
                  ticks = delta_qs;
                  arm_base = svc_clk.rtc_mono;
                  phasebank_model = 1;
              }
          }
          if (g_hot_env.ctsi_epoch_compare && !script_terminal_active &&
              !g_hot_env.ctsi_port0f_absolute &&
              !g_hot_env.ctsi_port0f_frameabs &&
              !g_hot_env.ctsi_port0f_phasebank && val && g_dsp) {
              CobbaRfContractState epoch_rf;
              uint16_t epoch_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              uint16_t epoch_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
              dsp54_diag_rf_contract_state(&epoch_rf);
              /* This candidate is deliberately post-SCH and serving-only.
               * It uses the persistent handset epoch rebased at SCH, not
               * the immutable BTS cursor and not the host RTC's raw phase.
               * Values outside one programmed frame retain the historical
               * one-shot behavior, leaving terminal/adjacent-table handling
               * as a separate unresolved contract. */
              if (epoch_rf.bts_locked &&
                  (epoch_mode == 2u || epoch_mode == 10u) &&
                  epoch_desc == 0x0050u) {
                  uint32_t period_qs = g_slottimer_framelen
                                     ? (uint32_t)g_slottimer_framelen + 1u
                                     : 5000u;
                  if ((uint32_t)val < period_qs) {
                      int64_t local_qs = (int64_t)(svc_clk.rtc_mono /
                                                   (uint64_t)g_slottimer_scale) +
                                         g_ctsi_epoch.phase_bias_qs;
                      int64_t phase = local_qs % (int64_t)period_qs;
                      uint32_t phase_qs;
                      uint32_t target_qs = (uint32_t)val;
                      uint32_t delta_qs;
                      if (phase < 0)
                          phase += period_qs;
                      phase_qs = (uint32_t)phase;
                      delta_qs = (target_qs + period_qs - phase_qs) %
                                 period_qs;
                      if (!delta_qs)
                          delta_qs = period_qs;
                      ticks = delta_qs;
                      arm_base = svc_clk.rtc_mono;
                      epoch_compare_model = 1;
                  }
              }
          }
          if ((g_hot_env.ctsi_port0f_persistent ||
               g_hot_env.ctsi_shared_phase) && !script_terminal_active &&
              !g_hot_env.ctsi_epoch_policy &&
              !g_hot_env.ctsi_epoch_compare &&
              !g_hot_env.ctsi_port0f_phasebank &&
              !g_hot_env.ctsi_port0f_phasebank_full && val && g_dsp) {
              CobbaRfContractState persistent_rf;
              uint16_t persistent_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
              dsp54_diag_rf_contract_state(&persistent_rf);
              /* The candidate starts only after a real SCH mapping and only
               * on the radio-event modes.  This keeps FCCH/SCH acquisition
               * and all non-radio timer users on the historical executor. */
              if (persistent_rf.bts_locked && g_ctsi_trace_epoch_generation &&
                  (persistent_mode == 2u || persistent_mode == 10u)) {
                  uint32_t period_qs = g_slottimer_framelen
                                     ? (uint32_t)g_slottimer_framelen + 1u
                                     : 5000u;
                  int64_t local_qs = (int64_t)(svc_clk.rtc_mono /
                                               (uint64_t)g_slottimer_scale) +
                                     g_ctsi_epoch.phase_bias_qs;
                  if ((uint32_t)val < period_qs) {
                      uint32_t target_phase = (uint32_t)val;
                      int64_t target_qs;
                      if (!g_ctsi_epoch.p0f_target_valid ||
                          g_ctsi_epoch.p0f_target_period_qs != period_qs) {
                          int64_t cycle = local_qs >= 0
                                        ? local_qs / (int64_t)period_qs
                                        : -(((-local_qs) + period_qs - 1u) /
                                           (int64_t)period_qs);
                          target_qs = cycle * (int64_t)period_qs +
                                     (int64_t)target_phase;
                      } else {
                          uint32_t previous_phase =
                              g_ctsi_epoch.p0f_target_phase_qs % period_qs;
                          uint32_t delta_phase =
                              (target_phase + period_qs - previous_phase) %
                              period_qs;
                          if (!delta_phase)
                              delta_phase = period_qs;
                          target_qs = (int64_t)g_ctsi_epoch.p0f_target_qs +
                                      (int64_t)delta_phase;
                      }
                      if (target_qs <= local_qs) {
                          int64_t missed = (local_qs - target_qs) /
                                           (int64_t)period_qs + 1;
                          target_qs += missed * (int64_t)period_qs;
                      }
                      g_ctsi_epoch.p0f_target_qs = (uint64_t)target_qs;
                      g_ctsi_epoch.p0f_target_period_qs = period_qs;
                      g_ctsi_epoch.p0f_target_phase_qs = (uint16_t)target_phase;
                      g_ctsi_epoch.p0f_target_valid = 1;
                      persistent_period_qs = period_qs;
                      persistent_phase_qs = (uint16_t)target_phase;
                      persistent_target_qs = (uint64_t)target_qs;
                      ticks = (uint64_t)(target_qs - local_qs);
                      if (!ticks)
                          ticks = 1u;
                      arm_base = svc_clk.rtc_mono;
                      persistent_model = 1;
                  } else {
                      /* 15000 and adjacent-table words are deliberately not
                       * interpreted here.  They terminate this diagnostic
                       * sub-frame script; their historical one-shot arm is
                       * still observable on the next branch. */
                      g_ctsi_epoch.p0f_target_valid = 0;
                  }
              }
          }
          /* The no-P04 P10/P0E install transaction makes the resident tuple
           * constructor and this event bank name one boundary terminal. Move
           * the first later 0ED8 compare forward by the captured active
           * 5000-qs period. The compare, INT2 and ROM handler still run; only
           * their hardware-bank terminal is selected one frame later. */
          ticks = dsp54_ctsi_install_boundary_adjust_p0f(
              g_bc, now, val, g_ctsi_port0f_generation, ticks);
          if (terminal_defer) {
              g_ctsi_terminal_deferred = 1;
              g_ctsi_terminal_deferred_host = svc_clk.rtc_mono;
              ++g_ctsi_terminal_defer_n;
              g_slottimer_deadline = 0;
              g_slottimer_qs = 0;
              g_bc->ctsi_port0f_active_value = 0;
              g_bc->ctsi_port0f_active_phasebank = 0;
              if (g_ctsi_terminal_defer_n <= 32u)
                  fprintf(stderr,
                          "[dsp54] CTSI-TERMINAL-DEFER park host=%llu "
                          "value=%04x mode=%04x desc=%04x idx=%04x "
                          "limit=%04x ticks=%u old_deadline=%llu "
                          "195b=%04x 195c=%04x\n",
                          (unsigned long long)svc_clk.rtc_mono, val,
                          dsp54_diag_data_peek(g_dsp, 0x00ACu),
                          dsp54_diag_data_peek(g_dsp, 0x194Cu),
                          dsp54_diag_data_peek(g_dsp, 0x19FEu),
                          dsp54_diag_data_peek(g_dsp, 0x19FFu),
                          (unsigned)ticks,
                          (unsigned long long)old_deadline,
                          dsp54_diag_data_peek(g_dsp, 0x195Bu),
                          dsp54_diag_data_peek(g_dsp, 0x195Cu));
          } else if (unified_suppress) {
              g_slottimer_deadline = 0;
              g_slottimer_qs = 0;
              g_bc->ctsi_port0f_active_value = 0;
              g_bc->ctsi_port0f_active_phasebank = 0;
          } else if (script_terminal_active) {
              g_slottimer_deadline = 0;
              g_slottimer_qs = 0;
              g_bc->ctsi_port0f_active_value = 0;
              g_bc->ctsi_port0f_active_phasebank = 0;
          } else if (shadow_program) {
              /* Keep the active bank exactly as it was at the ROM write.  The
               * pending shadow value is committed at the next long (frame)
               * compare edge in the scheduler below. */
           } else {
               g_slottimer_deadline = arm_base + ticks * (uint64_t)g_slottimer_scale;
               g_slottimer_qs = (uint32_t)ticks;
               g_bc->ctsi_port0f_active_value = val;
               g_bc->ctsi_port0f_active_phasebank =
                   (uint16_t)(phasebank_model != 0);
           }
          /* The window ledger is a pure post-model observation: it samples
           * the final compare selected above, after every opt-in policy has
           * made its own decision, without feeding that decision back. */
          ctsi_int2_window_arm_log(now, old_deadline, g_slottimer_deadline,
                                   (uint32_t)ticks);
           if (g_hot_env.ctsi_slottrace_on && bc) {
               int64_t now_qs = (int64_t)(svc_clk.rtc_mono /
                                          (uint64_t)g_slottimer_scale);
               int64_t fn = now_qs / 5000;
               if (fn >= (int64_t)g_hot_env.ctsi_slottrace_lo &&
                   fn <= (int64_t)g_hot_env.ctsi_slottrace_hi) {
                   Dsp54Status trace_st;
                   memset(&trace_st, 0, sizeof(trace_st));
                   if (g_dsp)
                       dsp54_diag_status(g_dsp, &trace_st);
                   unsigned pos = (unsigned)((now_qs >= 0) ? now_qs % 5000
                                                           : (5000 + now_qs % 5000) % 5000);
                   static unsigned g_ctsi_slottrace_n;
                   if (g_ctsi_slottrace_n++ < 200000u)
                       fprintf(stderr,
                               "[dsp54] SLOTTRACE #%u fn=%lld pos=%u val=%04x "
                               "ticks=%u ahead_qs=%llu deadline=%llu now=%llu "
                               "old=%llu counter=%u/%u shadow=%u/%u/%u "
                               "p0e=%04x p10_latch=%u/%04x mode=%04x desc=%04x pc=%04x "
                               "ifr=%04x imr=%04x st1=%04x p0f_gen=%llu trace_st_ifr_known=%04x\n",
                               g_ctsi_slottrace_n,
                               (long long)fn, pos, val, (unsigned)ticks,
                               (unsigned long long)(g_slottimer_deadline >
                                                    svc_clk.rtc_mono
                                                        ? (g_slottimer_deadline -
                                                           svc_clk.rtc_mono) / 12u
                                                        : 0u),
                               (unsigned long long)g_slottimer_deadline,
                               (unsigned long long)svc_clk.rtc_mono,
                               (unsigned long long)old_deadline,
                               g_ctsi_counter_block.count,
                               g_ctsi_counter_block.period,
                               g_ctsi_counter_block.shadow_valid ? 1u : 0u,
                               g_ctsi_counter_block.shadow_period,
                               g_ctsi_counter_block.shadow_edges,
                               g_ctsi_port0e_last_write,
                               g_ctsi_port10_latch_valid ? 1u : 0u,
                               g_ctsi_port10_latched_value,
                               dsp54_diag_data_peek(g_dsp, 0x00ACu),
                               dsp54_diag_data_peek(g_dsp, 0x194Cu),
                               trace_st.pc, trace_st.ifr, trace_st.imr,
                               trace_st.st1,
                               (unsigned long long)g_ctsi_port0f_generation, trace_st.ifr_known);
               }
           }
          if (g_log && negative_preload_model) {
              CobbaRfContractState preload_rf;
              dsp54_diag_rf_contract_state(&preload_rf);
              fprintf(stderr,
                      "[dsp54] CTSI-NEGATIVE-PRELOAD host=%llu pc=%04x "
                      "value=%04x signed=%d wrap_ticks=%u deadline=%llu "
                      "mode=%04x desc=%04x air=%u/%u/%c\n",
                      (unsigned long long)svc_clk.rtc_mono, dsp54_diag_pc(), val,
                      (int)(int16_t)val, (unsigned)ticks,
                      (unsigned long long)g_slottimer_deadline,
                      dsp54_diag_data_peek(g_dsp, 0x00ACu),
                      dsp54_diag_data_peek(g_dsp, 0x194Cu),
                      preload_rf.frame, preload_rf.pos,
                      preload_rf.burst ? preload_rf.burst : '-');
          }
          if (persistent_model) {
              fprintf(stderr,
                      "[dsp54] CTSI-PERSISTENT arm rtc=%llu mode=%04x "
                      "value=%04x phase=%u period=%u local_qs=%lld "
                      "target_qs=%llu ticks=%u deadline=%llu prev_valid=%u\n",
                      (unsigned long long)svc_clk.rtc_mono,
                      dsp54_diag_data_peek(g_dsp, 0x00ACu), val,
                      (unsigned)persistent_phase_qs,
                      (unsigned)persistent_period_qs,
                      (long long)((int64_t)(svc_clk.rtc_mono /
                                            (uint64_t)g_slottimer_scale) +
                                  g_ctsi_epoch.phase_bias_qs),
                      (unsigned long long)persistent_target_qs,
                      (unsigned)ticks,
                      (unsigned long long)g_slottimer_deadline,
                      (unsigned)g_ctsi_epoch.p0f_target_valid);
          }
          if (ctsi_epoch_candidate_enabled()) {
              g_ctsi_epoch.p0f_armed =
                  g_slottimer_deadline > svc_clk.rtc_mono;
              ctsi_epoch_log("p0f-arm", now,
                             g_ctsi_epoch.ft_next_snapshot,
                             g_ctsi_epoch.ft_next_snapshot,
                             old_deadline, g_slottimer_deadline, 0);
          }
          if (g_hot_env.ctsi_ledger && g_ctsi_arm_ledger_n < 512u &&
              (dsp54_diag_rf_bts_timeline() || g_hot_env.ctsi_ledger_legacy) &&
              (!g_hot_env.ctsi_ledger_eventonly ||
               dsp54_diag_pc() == 0x25F7u || dsp54_diag_pc() == 0x994Fu)) {
              CobbaRfContractState ctsi_arm_rf;
              Dsp54Status ctsi_arm_st;
              dsp54_diag_rf_contract_state(&ctsi_arm_rf);
              /* The BTS ledger is acquisition-scoped: suppress pre-FCCH
               * timer churn, while the explicit legacy knob permits the
               * same arm sequence to be captured without a BTS lock. */
              if (g_hot_env.ctsi_ledger_legacy || ctsi_arm_rf.bts_locked) {
                  dsp54_diag_status(g_dsp, &ctsi_arm_st);
                  uint16_t event_index = ctsi_arm_st.ar[4];
                  uint16_t event_limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
                  uint16_t event_handler = dsp54_diag_data_peek(
                      g_dsp, (uint16_t)(0xB000u + event_index));
                  uint16_t event_delta = dsp54_diag_data_peek(
                      g_dsp, (uint16_t)(0xB007u + event_index));
                  uint16_t drom_handler_addr = (uint16_t)(0xB000u + event_index);
                  uint16_t drom_delta_addr = (uint16_t)(0xB007u + event_index);
                  uint16_t drom_index_cell = dsp54_diag_data_peek(g_dsp, 0x19FEu);
                  uint16_t drom_limit_cell = dsp54_diag_data_peek(g_dsp, 0x19FFu);
                  uint16_t acc_lo = (uint16_t)(ctsi_arm_st.acc_a & 0xFFFFu);
                  uint16_t raw_p10 = (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu);
                  uint16_t model_p10 = ctsi_epoch_port10(now);
                  const char *compare_action =
                      ctsi_trace_compare_action(old_deadline,
                                                g_slottimer_deadline,
                                                svc_clk.rtc_mono);
                  fprintf(stderr,
                          "[dsp54] CTSIARM #%u rtc=%llu host=%llu qs=%u "
                          "old_deadline=%llu deadline=%llu base=%llu phase_model=%d abs_model=%d frameabs_model=%d epoch_compare_model=%d phasebank_model=%d unified_model=%d unified_suppress=%d unified_phase=%u script_model=%d script_kind=%d script_prev=%04x script_seq=%u pc=%04x mode=%04x "
                          "desc=%04x ar3=%04x ar4=%04x event=%04x/%04x "
                          "handler=%04x delta=%04x drom=%04x/%04x "
                          "idxcell=%04x limitcell=%04x acclo=%04x "
                          "local=%04x/%04x/%04x/%04x "
                          "air=%u/%u/%c frameflag=%04x bts=%u "
                          "raw_p10=%04x model_p10=%04x epoch_bias_qs=%lld "
                          "epoch_gen=%llu p0f_gen=%llu compare_bank=%s "
                          "shadow_gen=%llu shadow_active=%llu "
                          "compare_action=%s pending_before=%u\n",
                          ++g_ctsi_arm_ledger_n,
                          (unsigned long long)svc_clk.rtc_mono,
                          (unsigned long long)g_host_cycle,
                          (unsigned)ticks,
                          (unsigned long long)old_deadline,
                          (unsigned long long)g_slottimer_deadline,
                          (unsigned long long)arm_base,
                          phase_preserve,
                          g_hot_env.ctsi_port0f_absolute,
                          frameabs_model,
                          epoch_compare_model,
                          phasebank_model,
                          unified_model,
                          unified_suppress,
                          (unsigned)unified_phase_qs,
                          script_mode_active,
                          script_step_kind,
                          script_prev_before,
                          g_ctsi_port0f_script_seq,
                          dsp54_diag_pc(),
                          dsp54_diag_data_peek(g_dsp, 0x00ACu),
                          dsp54_diag_data_peek(g_dsp, 0x194Cu),
                          ctsi_arm_st.ar[3], ctsi_arm_st.ar[4],
                          event_index, event_limit, event_handler, event_delta,
                          drom_handler_addr, drom_delta_addr,
                          drom_index_cell, drom_limit_cell, acc_lo,
                          dsp54_diag_data_peek(g_dsp, 0x0913u),
                          dsp54_diag_data_peek(g_dsp, 0x0914u),
                          dsp54_diag_data_peek(g_dsp, 0x0915u),
                          dsp54_diag_data_peek(g_dsp, 0x0916u),
                          ctsi_arm_rf.frame, ctsi_arm_rf.pos,
                          ctsi_arm_rf.burst ? ctsi_arm_rf.burst : '-',
                          dsp54_diag_data_peek(g_dsp, 0x195Cu),
                          ctsi_arm_rf.bts_locked,
                          raw_p10, model_p10,
                          (long long)g_ctsi_epoch.phase_bias_qs,
                          (unsigned long long)g_ctsi_trace_epoch_generation,
                          (unsigned long long)g_ctsi_port0f_generation,
                          ctsi_compare_bank_label(),
                          (unsigned long long)g_ctsi_shadow_bank_generation,
                          (unsigned long long)g_ctsi_shadow_active_generation,
                          compare_action,
                          old_deadline > svc_clk.rtc_mono);
              }
          }
          if (g_hwtrace) {
              uint16_t timer_mode = dsp54_diag_data_peek(g_dsp, 0xACu);
              uint16_t timer_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
              int timer_xcch = timer_mode == 2u && timer_desc == 0x0050u;
              unsigned *timer_quota = timer_xcch
                                    ? &g_hwtrace_xcch_timer_arm_n
                                    : &g_hwtrace_timer_arm_n;
              if (dsp54_diag_hwtrace_take(timer_quota)) {
              CobbaRfContractState rf;
              dsp54_diag_rf_contract_state(&rf);
              fprintf(stderr,
                      "[hwtrace] TIMER arm host=%llu dsp=%llu mcu=%llu "
                      "qs=%u scale=%ld deadline=%llu pc=%04x mode=%04x desc=%04x "
                      "fn=%04x phase=%04x capture=%u ",
                      (unsigned long long)g_host_cycle,
                      (unsigned long long)svc_clk.dsp_steps,
                      (unsigned long long)svc_clk.rtc_mono, (unsigned)ticks,
                      g_slottimer_scale,
                      (unsigned long long)g_slottimer_deadline,
                      dsp54_diag_pc(), timer_mode, timer_desc,
                      dsp54_diag_data_peek(g_dsp, 0x0913u),
                      dsp54_diag_data_peek(g_dsp, 0x193Du), timer_xcch);
              hwtrace_rf_state(&rf);
              fprintf(stderr, "\n");
              }
          }
          /* PC classification is permitted only inside explicit diagnostic
           * probes.  It must never arm canonical timer behavior. */
          if ((g_fcchpairtrace || g_hot_env.ctsi_hold_presch_compare) &&
              dsp54_diag_pc() == 0x994Fu)
              g_schtimer_diag_armed = 1;
          if (g_fcchpairtrace && dsp54_diag_pc() == 0x994Fu) {
              static unsigned post_sync_arms;
              if (post_sync_arms++ < 32)
                  fprintf(stderr,
                      "[dsp54] SCHTIMER arm#%u pa15=%u deadline=%llu now=%llu pc=%04x p1=%04x p2=%04x\n",
                      post_sync_arms, val,
                      (unsigned long long)g_slottimer_deadline,
                      (unsigned long long)svc_clk.rtc_mono, dsp54_diag_pc(),
                      dsp54_hpi_read(g_dsp, g_port1_addr),
                      dsp54_hpi_read(g_dsp, g_port2_addr));
          }
          if (g_log) { static unsigned n; if (++n <= 8) fprintf(stderr,
              "[dsp54] SLOTTIMER armed: pa15=%u qs (deadline @rtc %llu, now %llu)  dsp_pc=0x%04X\n",
              val, (unsigned long long)g_slottimer_deadline,
              (unsigned long long)svc_clk.rtc_mono, dsp54_diag_pc()); }
      }
      if (rom4_legacy_timer && g_slottimer && pa == 0x0E) {
          if (!(g_hot_env.ctsi_port0e_shadow_reload &&
                g_ctsi_trace_epoch_generation))
              g_slottimer_framelen = val;
          /* CTSI-P0E-PERIODIC: port 0x0E is the frame-period surface (4999 ->
           * 5000 qs; FRAMETICK already derives its autonomous INT0 cadence
           * from this same latch as framelen+1).  A write arms the shared
           * one-shot compare when idle; the expiry re-arms from the live
           * latch iff no port-0x0F write intervened (generation-guarded),
           * yielding the autonomous periodic bit3 the 8210 GO-service
           * program (P0E=4999, no P0F follow-up) expects.  A P0F write
           * always overrides — its write-boundary generation bump retires
           * the P0E cadence — so the P0F storm path is bit-identical
           * (5110's first P0F lands 4 rtc cycles after its P0E write).
           * DSP54_CTSI_P0E_PERIODIC=0 opts out for A/B. */
          if (val && !g_slottimer_deadline && bc &&
              dsp54_faithful("DSP54_CTSI_P0E_PERIODIC")) {
              uint64_t p0e_scale = (uint64_t)(g_slottimer_scale > 0
                                              ? g_slottimer_scale : 12);
              g_slottimer_qs = (uint32_t)val + 1u;
              g_slottimer_deadline = svc_clk.rtc_mono +
                                     (uint64_t)g_slottimer_qs * p0e_scale;
              g_slottimer_p0e_armed = 1;
              g_slottimer_p0e_armed_gen = g_ctsi_port0f_generation;
          }
      } }
    if (pa == 0x0Eu && rom4_legacy_timer) {
        uint64_t scale = g_slottimer_scale > 0
                       ? (uint64_t)g_slottimer_scale : 12u;
        int frame_anchor_commit =
            g_ctsi_port10_latch_valid && bc &&
            svc_clk.rtc_mono >= g_ctsi_port10_latched_rtc &&
            svc_clk.rtc_mono - g_ctsi_port10_latched_rtc < scale;
        /* Arm against the still-active counter bank.  Normal P0E programming
         * below replaces its 5000-qs period with 9375, so ordering is part of
         * the external transaction contract. */
        (void)dsp54_ctsi_install_boundary_p0e(
            g_bc, now, val, frame_anchor_commit, g_port4_latch,
            g_ctsi_port10_latched_value, g_ctsi_port0f_generation);
        dsp54_ctsi_counter_program_p0e(g_bc, now, val,
                                       frame_anchor_commit);
        g_ctsi_port10_latch_valid = 0;
    }
    if (pa == 0x0Fu && rom4_legacy_timer)
        ctsi_candidate_p0f_program(now, val, ctsi_candidate_p0f_old_deadline,
                                   g_slottimer_deadline);
    if (pa == 0x0Fu && rom4_legacy_timer)
        g_ctsi_port10_latch_valid = 0;
    if (pa == 0x0Fu &&
        ctsi_epoch_candidate_enabled() &&
        !g_slottimer)
        ctsi_epoch_log("p0f-arm", now,
                       g_ctsi_epoch.ft_next_snapshot,
                       g_ctsi_epoch.ft_next_snapshot,
                       g_slottimer_deadline, g_slottimer_deadline, 0);
    // COBBA serial register-select: the select word on port 0x2C is (reg | 0x10) for a READ
    // (0x465C) or (reg & ~0x10) for a WRITE (0x4604). Low nibble = register address, bit4 = R/W.
    // Latch addr + direction; a WRITE select commits the value last written to port 0x2D into
    // the register file (faithful: 0x4604 wrote port 0x2D=data, then port 0x2C=reg&~0x10).
    { static int cob = -1; if (cob < 0) cob = dsp54_faithful("DSP54_COBBA");
      if (cob && pa == 0x2C) { cobba_lazy();
          dsp54_bridge_cobba_select(g_bc, val);
          if (g_cobbalog)
              fprintf(stderr, "[cobba] %c sel 0x2C<=0x%02X reg=0x%02X%s  dsp_pc=0x%04X\n",
                      g_cobba.rw ? 'R' : 'W', val & 0xFF, g_cobba.addr,
                      g_cobba.rw ? "" : " (write)", dsp54_diag_pc());
      }
      // capture the last value written to port 0x2D (the COBBA write data, latched before the
      // 0x2C write-select commits it).
      if (cob && pa == 0x2D) { cobba_lazy(); g_cobba_p2d_last = val; } }
    // COBBA/MAD parallel datapath write latch and RF synthesizer state.
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(svc_rf);
    if (svc_rf && cobba_rf_enabled(&cobba_owner3)) {
        (void)dsp54_rf_synth_port_write(g_bc, pa, val);
        /* Port 0x04 belongs to the recurrent RF-control script and latches
         * the completed slot-0 capture in the front end.  This peripheral
         * edge is deliberately independent of DSP descriptor RAM; captures
         * which are not selected for later mode-2 readout simply expire. */
        if (pa == 0x04 && !timed_output_selected) {
            const Dsp54RfP04Result capture_profile =
                dsp54_rf_p04_result_for_topology(
                    (Dsp54RfProtocol)svc_radio.dsp_image_protocol, val,
                    (Dsp54RfTopology)svc_radio.rf_topology);
            CobbaRfCaptureSetupState setup_before, setup_after;
            unsigned setup_published = 0;
            unsigned setup_rearmed = 0;
            CobbaRfLatchResult latch_result;
            CobbaRfSampleObserverContext *producer_context = NULL;
            hot_env_lazy();
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(svc_rf);

            if (g_hot_env.rf_capture_setup32)
                cobba_rf_capture_setup_state(&cobba_owner4, &setup_before);
            /* P04 begins a new finite front-end transaction. Any incomplete
             * P29 ownership sequence belonged to the replaced image. */
            g_bc->capture_p29_stage = 0u;
            CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(svc_rf);
            if (dsp54_diag_private_observation_enabled()) {
                Dsp54BridgeCtx *observer_bridge =
                    dsp54_rf_monitor_bridge_from_opaque(
                        opaque, &producer_context);
                if (observer_bridge != bc)
                    producer_context = NULL;
            }
            latch_result = cobba_rf_latch_frame_capture_with_observer(
                &cobba_owner5, c54x_rf_channel(svc_rf),
                capture_profile.capture_geometry, producer_context);
            /* P04 consumes one image from an explicitly armed xCCH capture. */
            if (cobba_rf_xcch_pending(&cobba_owner5))
                cobba_rf_align_next_xcch(&cobba_owner5);
            rf_capture_lifecycle_emit(now, svc_rf, "p04-latch", "capture-latched");
            /* A new completed slot capture replaces the front-end buffer and
             * is therefore a new readout transaction.  Rearm on this
             * peripheral edge rather than on DSP descriptor or payload
             * state. */
            g_rf_capture_readout_armed = 0;
            if (g_hot_env.rf_capture_setup32) {
                CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(svc_rf);
                cobba_rf_capture_setup_state(&cobba_owner7, &setup_after);
                setup_published = setup_after.capture_epoch !=
                                  setup_before.capture_epoch;
                /* The epoch check is deliberately separate from arm's
                 * validity/generation checks: a failed P04 must never revive
                 * a marker for the previous capture image. */
                /* P04 only publishes the peripheral-owned token. The later
                 * complete P29 transaction transfers it to P27 readout. */
                CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(svc_rf);
                cobba_rf_capture_setup_state(&cobba_owner8, &setup_after);
                if (g_hot_env.rf_capture_setup32_trace &&
                    (!bc || svc_clk.dsp_steps >=
                               g_hot_env.rf_capture_setup32_trace_after))
                    fprintf(stderr,
                            "[dsp54] RF-CAPTURE-SETUP32 P04 host=%llu "
                            "dsp=%llu rtc=%llu pre="
                            "e%u g%u/%u ag%u v%u a%u p%u c%u/%u f%u post="
                            "e%u g%u/%u ag%u v%u a%u p%u c%u/%u f%u "
                            "published=%u rearm=%u latch=%u\n",
                            (unsigned long long)g_host_cycle,
                            (unsigned long long)svc_clk.dsp_steps,
                            (unsigned long long)svc_clk.rtc_mono,
                            setup_before.capture_epoch,
                            setup_before.capture_block_generation,
                            setup_before.fifo_block_generation,
                            setup_before.capture_setup_arm_generation,
                            setup_before.capture_valid,
                            setup_before.capture_active,
                            setup_before.setup_pending,
                            setup_before.capture_cursor,
                            setup_before.capture_count,
                            setup_before.fifo_count,
                            setup_after.capture_epoch,
                            setup_after.capture_block_generation,
                            setup_after.fifo_block_generation,
                            setup_after.capture_setup_arm_generation,
                            setup_after.capture_valid,
                            setup_after.capture_active,
                            setup_after.setup_pending,
                            setup_after.capture_cursor,
                            setup_after.capture_count,
                            setup_after.fifo_count,
                            setup_published, setup_rearmed, (unsigned)latch_result);
                rf_capture_setup_trace_p04(now, svc_rf, &setup_before, &setup_after);
            }
        }
        if (pa == 0x29u) {
            uint16_t old_capture_stage;
            int capture_terminal;
            int image_terminal;
            hot_env_lazy();
            old_capture_stage = g_bc->capture_p29_stage;
            capture_terminal = ctsi_capture_p29_sequence_advance(
                &g_bc->capture_p29_stage, val,
                (g_port3_latch & 1u) != 0, g_port4_latch);
            image_terminal = ctsi_measurement_p29_image_advance(
                &g_bc->ctsi_p29_image_state, val,
                (g_port3_latch & 1u) != 0, g_port4_latch);
            if (image_terminal) {
                if (g_hot_env.ctsi_p29_sweep_trace)
                    fprintf(stderr,
                            "[dsp54] CTSI-P29-IMAGE complete edge=p29-%04x "
                            "host=%llu dsp=%llu p03=%04x p04=%04x\n",
                            val, (unsigned long long)svc_clk.rtc_mono,
                            (unsigned long long)svc_clk.dsp_steps,
                            g_port3_latch, g_port4_latch);
            }
            if (ctsi_measurement_p29_sweep_advance(
                    &g_bc->ctsi_p29_sweep_state, val,
                    (g_port3_latch & 1u) != 0, g_port4_latch) &&
                g_hot_env.ctsi_p29_sweep_trace)
                dsp54_ports_trace_ctsi_p29_sweep(val,
                                                     svc_clk.rtc_mono,
                                                     svc_clk.dsp_steps,
                                                     g_port3_latch,
                                                     g_port4_latch);
            if (capture_terminal &&
                g_bc->ctsi_port0f_phasebank_selected ==
                    DSP54_CTSI_P0F_SELECTED_OFF)
                g_bc->ctsi_port0f_phasebank_selected =
                    DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
            rf_capture_setup_trace_p29(now, svc_rf, val, old_capture_stage,
                                       (unsigned)(capture_terminal != 0));
            CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(svc_rf);
            /* A committed SCH window has its own live RF deadline. Its
             * P29 terminal leaves the older finite receive image idle. */
            if (g_hot_env.rf_capture_setup32 && capture_terminal &&
                g_bc->fcch_epoch_stage != FCCH_EPOCH_COMMITTED &&
                !g_rf_capture_readout_armed &&
                cobba_rf_latched_capture_setup_arm(&cobba_owner11)) {
                if (g_hot_env.rf_capture_setup32_trace &&
                    (!bc || svc_clk.dsp_steps >=
                               g_hot_env.rf_capture_setup32_trace_after))
                    dsp54_ports_trace_setup32_arm(g_host_cycle,
                                                    svc_clk.dsp_steps,
                                                    svc_clk.rtc_mono,
                                                    old_capture_stage);
            }
        }
        if (pa == 0x03) {
            uint16_t old = g_rxstream_on;
            /* Port 0x03 gates the DSP-visible FIFO/readout producer.  RF
             * reception and slot capture have already occurred at p04; this
             * edge must not be interpreted as the start of air reception. */
            g_rxstream_on = (uint16_t)(val & 1u);
            /* UNFAITHFULL cadence only: an actual close retires the grid.
             * Preserve the O3o one-shot control; reopening never auto-arms. */
            if (old && !g_rxstream_on &&
                dsp54_bridge_pa09_scheduler_owned(bc))
                dsp54_bridge_pa09_probe_cancel(bc, now, g_host_cycle,
                    DSP54_PA09_CANCEL_RX_CLOSED);
            if (!old && g_rxstream_on)
                g_bc->ctsi_rx_frame_hold = 0u;
            if (old != g_rxstream_on) {
                hot_env_lazy();
                if (g_hot_env.p03schedtrace_on)
                    p03schedtrace_emit(svc_clk.rtc_mono, svc_clk.dsp_steps, dsp54_diag_pc(), "p03-edge",
                                       g_rxstream_on);
            }
            CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(svc_rf);
            /* A fresh PA09 receive window owns its own FIFO blocks. Any
             * unread words from the closed window have no producer edge
             * in this window and would leave its first compare busy. */
            if (!old && g_rxstream_on && timed_output_selected && pa09_scheduler)
                cobba_rf_discard_closed_capture(&cobba_owner9);
            cobba_rf_set_rx_enabled(&cobba_owner9, g_rxstream_on != 0);
            /* Observe the actual receiver-enable edge for both ROM families.
             * ROM6 bypasses the legacy block-deadline scheduler below, so
             * placing this note there loses genuine continuing TCH service.
             * The ledger validates the frozen BTS assignment itself. */
            if (!old && g_rxstream_on && svc_rf)
                cobba_rf_traffic_service_note(&cobba_owner9);
            /* ROM6: pa09 acquisition lifecycle starves the DSP radio task
             * (fwd-tree proof: latch @44942384 with it gated off). ROM4 keeps
             * the full lifecycle byte-identical. */
            if (!old && g_rxstream_on && !dsp54_bridge_requests_selected(bc))
                dsp54_bridge_pa09_probe_acquisition_open(bc, &cobba_owner9);
            else if (old && !g_rxstream_on && !dsp54_bridge_requests_selected(bc))
                pa09_close_replay_irq =
                    dsp54_bridge_pa09_probe_acquisition_close(bc);
            hot_env_lazy();
            if (old != g_rxstream_on) {
                g_rf_capture_readout_armed = 0;
                if (old) {
                    cobba_rf_latched_capture_setup_invalidate(svc_rf);
                    g_bc->capture_p29_stage = 0u;
                }
                if (!old && g_rxstream_on)
                    rf_capture_p03_assigned_handoff(now, svc_rf);
                rf_capture_lifecycle_emit(now, svc_rf, g_rxstream_on ? "p03-arm" : "p03-disarm",
                                           g_rxstream_on ? "rx-enable" : "rx-disable");
            }
            if (g_hot_env.ctsi_rx_block_clock && old != g_rxstream_on)
                dsp54_bridge_rf_edge_p03_transition(
                    bc, svc_clk, now, svc_radio, old);
            if (!old && g_rxstream_on)
                rf_window_begin();
            /*
             * INT0 is the COBBA receive-block request while the stream is
             * enabled. Closing the one-shot receiver also withdraws that
             * peripheral request. A request latched during the final block
             * ISR must not survive the port-3 clear as a spurious next block.
             */
            if (old && !g_rxstream_on && g_dsp) {
                dsp54_interrupt_clear(g_dsp, 16);
                if (pa09_close_replay_irq)
                    dsp54_bridge_interrupt(bc, 16);
            }
            if (old && !g_rxstream_on)
                rf_window_end();
            /* p03 is otherwise hot in audio/idle paths.  Only a real stream
             * transition can be relevant to the 0x44AD/0x44BE receive-window
             * sites, so keep the opt-in ledger off steady-state p03 writes. */
            if (g_hot_env.port040b_trace && old != g_rxstream_on)
                port040b_trace(now, pa, val);
            if ((g_rflog || g_fcchpairtrace) &&
                old != g_rxstream_on)
            {
                Dsp54Status rx_st;
                dsp54_diag_status(g_dsp, &rx_st);
                fprintf(stderr,
                        "[rf] rxstream %u->%u mode=%u logch=%04x sched=%04x "
                        "dsp_pc=%04x cycle=%llu rf=%u/%u read=%u ifr-cleared=%u "
                        "local=%04x/%04x/%04x/%04x raw_p10=%04x model_p10=%04x "
                        "epoch_bias_qs=%lld epoch_gen=%llu p0f_gen=%llu "
                        "p0f_deadline=%llu compare_bank=%s "
                        "shadow_gen=%llu shadow_active=%llu "
                        "event_idx=%04x event_limit=%04x state=%04x ifr=%04x imr=%04x rx_st_ifr_known=%04x\n",
                        old, g_rxstream_on,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0xAC) : 0,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0x121F) : 0,
                        g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194C) : 0,
                        dsp54_diag_pc(), (unsigned long long)g_host_cycle,
                        dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(), dsp54_diag_rf_time(),
                        old && !g_rxstream_on,
                        dsp54_diag_data_peek(g_dsp, 0x0913u),
                        dsp54_diag_data_peek(g_dsp, 0x0914u),
                        dsp54_diag_data_peek(g_dsp, 0x0915u),
                        dsp54_diag_data_peek(g_dsp, 0x0916u),
                        (uint16_t)((svc_clk.rtc_mono / 12u) & 0xffffu),
                        ctsi_epoch_port10(now),
                        (long long)g_ctsi_epoch.phase_bias_qs,
                        (unsigned long long)g_ctsi_trace_epoch_generation,
                        (unsigned long long)g_ctsi_port0f_generation,
                        (unsigned long long)g_slottimer_deadline,
                        ctsi_compare_bank_label(),
                        (unsigned long long)g_ctsi_shadow_bank_generation,
                        (unsigned long long)g_ctsi_shadow_active_generation,
                        dsp54_diag_data_peek(g_dsp, 0x19FEu),
                        dsp54_diag_data_peek(g_dsp, 0x19FFu),
                        dsp54_diag_data_peek(g_dsp, 0x195Bu),
                        rx_st.ifr, rx_st.imr, rx_st.ifr_known);
            }
            if (alignment_before_valid) {
                CobbaRfContractState alignment_after;
                uint64_t scale = g_slottimer_scale > 0
                               ? (uint64_t)g_slottimer_scale : 12u;
                if (dsp54_diag_rf_alignment_snapshot(&alignment_after))
                    dsp54_diag_rf_alignment_trace_emit(
                        g_rxstream_on ? "p03-open" : "p03-close",
                        g_host_cycle, svc_clk.dsp_steps, svc_clk.rtc_mono,
                        p03_old, val, p04_old, 0u,
                        svc_clk.rtc_mono / scale,
                        g_bc ? g_bc->fcch_epoch_origin_qs : 0u,
                        svc_rf->radio.legacy_rf_rx_window ? 56u : 0u,
                        &alignment_before, &alignment_after);
            }
        }
        /* Observer-only join: capture the complete external P03 value and the
         * producer deadline after all normal lifecycle handling above.  Keep
         * this outside the verbose RF logger so the deferred ledger works in
         * a quiet run and performs no I/O on the hot callback. */
        if ((p03_old & 1u) != (val & 1u)) {
            ctsi_rx_edge_ledger_p03(
                now, svc_rf, p03_old, val, p04_old,
                g_bc->ctsi_port0f_active_value,
                bc ? svc_clk.rtc_mono : 0u,
                rx_edge_rf_before, g_rf_block_next);
            p0000_window_p03(
                now, svc_rf, p03_old, val, p04_old,
                g_bc->ctsi_port0f_active_value,
                bc ? svc_clk.rtc_mono : 0u,
                rx_edge_rf_before, g_rf_block_next);
        }
    }
    if (pa == DSP54_ACCIF_TX_PORT) {
        (void)dsp54_accessory_write(&bc->accessory, dsp54_bridge_accif_baud(bc), val, now.mono_cycles);
    } else if (pa >= 0x30 && pa <= 0x3F) { cobba_par_lazy();
        if (g_cobba_par.on) {
            if (pa == 0x3Cu)
                cobba_p39_control(val);
            else if (pa == 0x39u)
                cobba_p39_write(val);
            cobba_parallel_latch_write(&g_cobba_par, pa, val);
            if (g_cobbalog && g_cobba_par.nwr_port <= 64)
                fprintf(stderr, "[cobba] PAR port(%02Xh)<=0x%04X  dsp_pc=0x%04X (#%u)\n",
                        pa, val, dsp54_diag_pc(), g_cobba_par.nwr_port);
        } }
        dsp54_diag_commlog_portw(svc_clk.dsp_steps, pa, val);
    /* Firmware owns the PA2 accept mask, independently of API payload. */
    if (pa == 0x02 && bc) {
        /* ORIGIN_DSP: this landing runs synchronously inside the DSP's own
         * PORTW instruction (core 0x75 arm -> bridge_port_write -> here),
         * same clock domain as the DSP core — never an async host conflict. */
        if (dsp54_bridge_request_ports_independent(g_bc))
            dsp54_bridge_requests_write_pa2(g_bc, val);
        else if (g_dsp)
            dsp54_hpi_write_origin(g_dsp, g_port2_addr, val,
                                   DSP54_HPI_ORIGIN_DSP);
        else
            mcu_set_word(svc_mem, g_port2_addr, val);
        /* Keep ROM5/6 FIQ1 and timed-output completion pending across PA2
         * masking. Their guest acknowledgements are PA1 writes. */
        if (g_dsp && dsp54_bridge_requests_selected(g_bc)) {
            if (g_cmdlevel < 0)
                g_cmdlevel = dsp54_faithful("DSP54_CMDLEVEL");
            if (g_cmdlevel) {
                uint16_t dmask = HOSTCMD_DISPATCH_MASK &
                                 (uint16_t)~(0x1002u | DSP54_ACCIF_P1_SERIAL);
                uint16_t clr;
                slottimer_lazy();
                if (g_slottimer)
                    dmask &= (uint16_t)~0x0008u;
                clr = (uint16_t)(val & dmask);
                dsp54_bridge_requests_ack(g_bc, clr);
            }
        } else if (g_dsp) {
            if (g_cmdlevel < 0) g_cmdlevel = dsp54_faithful("DSP54_CMDLEVEL");
            if (g_cmdlevel) {
                uint16_t req = dsp54_bridge_request_ports_independent(g_bc)
                    ? dsp54_bridge_requests_read_pa1(g_bc)
                    : dsp54_hpi_read(g_dsp, g_port1_addr);
                /* PA2 masking does not acknowledge the per-post event. */
                uint16_t dmask = HOSTCMD_DISPATCH_MASK & (uint16_t)~0x0002u;
                uint16_t clr = (uint16_t)(val & dmask);
                /* Keep a timer pending across another source's service. */
                slottimer_lazy();
                if (g_slottimer) clr &= (uint16_t)~0x0008u;
                /* ORIGIN_DSP: the DSP's own PORTW ack-clear (reader's domain). */
                if (dsp54_bridge_request_ports_independent(g_bc))
                    dsp54_bridge_requests_ack(g_bc, clr);
                else if (req & clr)
                    dsp54_hpi_write_origin(g_dsp, g_port1_addr, (uint16_t)(req & ~clr), DSP54_HPI_ORIGIN_DSP);
            }
        }
        cmdlevel_eval(svc_clk.dsp_steps);   // mask changed: the ISR's ack + exit pulse-restore re-edge here
    }
    // pa1 WRITES are the DSP->MCU STATUS latch, physically separate from the pa1 READ register
    // (= the MCU's command word at g_port1_addr): the boot report (0x8DA8 port1=0x0700), the
    // 0x1C-group handler (0x362F port1=0x001C) and the version handler (0x8EDF port1=0x0200)
    // would all CLOBBER the in-flight command if landed on the read cell. Route to the opt-in
    // asymmetric target (DSP54_PORT1WADDR) or drop — never to g_port1_addr.
    if (pa == 0x01 && bc && !g_dsp) mcu_set_word(svc_mem, g_port1_addr, val);   // legacy stub path only
    // Selected-ROM6 reciprocal-latch hypothesis: a DSP PORT1 bit1 ACK clears
    // the independent request and raises MCU FIQ1. The bus callback above is
    // the opposite write-strobe edge; neither modeled edge proves silicon
    // wiring. Other profiles retain their existing compatibility behavior.
    if (pa == 0x01 && bc && g_dsp) {
        if (g_cmdlevel < 0) g_cmdlevel = dsp54_faithful("DSP54_CMDLEVEL");
        if (g_cmdlevel) {
            if (dsp54_bridge_requests_selected(bc)) {
                uint16_t req = dsp54_bridge_requests_read_pa1(bc);
                uint16_t clr = (uint16_t)(val & HOSTCMD_DISPATCH_MASK);
                uint16_t effective;
                uint8_t dsp_pa1_ack = (uint8_t)((clr & 0x0002u) != 0u);
                Dsp54RfCounterRequestDetail request_detail = { 0 };
                if (dsp_pa1_ack) {
                    uint8_t mask_valid = 0u;
                    request_detail.mask = dsp54_bridge_requests_peek_pa2(
                        bc, &mask_valid);
                    request_detail.mask_valid = mask_valid;
                }
                (void)dsp54_bridge_requests_ack(bc, clr);
                effective = dsp54_bridge_requests_read_pa1(bc);
                if (req & clr & DSP54_ACCIF_P1_RX)
                    dsp54_accessory_ack_rx(&bc->accessory, dsp54_bridge_accif_baud(bc), svc_clk.rtc_mono);
                if (dsp_pa1_ack) {
                    Dsp54MachineStamp now = {
                        svc_clk.rtc_mono, svc_clk.dsp_steps
                    };
                    if (svc_irq.raise_fiq)
                        svc_irq.raise_fiq(svc_irq.ctx, 1u);
                    ctsi_counter_request_trace(
                        bc, now, DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK,
                        req, clr, effective, &request_detail);
                }
                if (frame_counter_selected && ((req | val) & (0x0008u | 0x1000u)))
                    dsp54_bridge_rf_counter_trace_p01(
                        &bc->rf_frame_counter,
                        ctsi_counter_stamp(bc, svc_clk.rtc_mono),
                        DSP54_RF_COUNTER_P01_CAUSE_DSP_ACK, 0u,
                        req, val, effective,
                        g_hot_env.ctsi_port0f_trace, NULL);
            } else {
            uint16_t req = dsp54_bridge_request_ports_independent(bc)
                ? dsp54_bridge_requests_read_pa1(bc)
                : dsp54_hpi_read(g_dsp, g_port1_addr);
            /* ROM4 retains its INT2/notification policy. Its W1C operates
             * on the peripheral latch, never the COBBA parameter at API854. */
            uint16_t clr = (uint16_t)(val & HOSTCMD_DISPATCH_MASK);
            if (frame_counter_selected && ((req | val) & 0x0008u))
                dsp54_bridge_rf_counter_trace_p01(
                    &bc->rf_frame_counter,
                    ctsi_counter_stamp(bc, svc_clk.rtc_mono),
                    DSP54_RF_COUNTER_P01_CAUSE_DSP_ACK, g_port1_addr,
                    req, val, (uint16_t)(req & (uint16_t)~clr), 1, NULL);
            /* ORIGIN_DSP: the DSP's own PORTW ack-clear (reader's domain). */
            if (dsp54_bridge_request_ports_independent(bc))
                dsp54_bridge_requests_ack(bc, clr);
            else if (req & clr)
                dsp54_hpi_write_origin(g_dsp, g_port1_addr, (uint16_t)(req & ~clr), DSP54_HPI_ORIGIN_DSP);
            }
        }
        cmdlevel_eval(svc_clk.dsp_steps);
    }
    // DSP54_FIQ0OUT=1: the FAITHFUL DSP->MCU ring-post interrupt. The MDIRCV enqueue
    // (PROM 0x37CE) signals the MCU with `port(1h) = 1` at 0x3807 after writing a ring
    // entry + advancing the tail; the MCU's FIQ0 handler (0x2EE9B6 -> 0x2C2824) drains
    // head->tail. Raise FIQ0 on exactly that signal — the same line the rom4 body raises for
    // its MODELLED ring (dsp_rom4.c mdircv deposit). Default OFF + env-gated. NOTE: gated downstream
    // of a real blocker — the DSP's task bitmap [0x6E4] is 0 (the enable handlers in the
    // 0x8Exx host-cmd region never fire because the MCU's task-enable commands are absorbed
    // by the HLE), so the enqueue never runs and port1 never sees val=1 yet. This lands the
    // correct wiring; the unlock is retiring the HLE so the real DSP gets those commands.
    // NOTE: the real DSP writes port(1)=0x0100 @PC 0xB7E1 in the co-sim boot, but it is NOT
    // a validated MDIRCV doorbell — the real DSP never advances the MDIRCV tail at boot (0x101C8
    // stays 0x80 with the HLE off), so wiring FIQ0 to it raises a spurious interrupt on an empty
    // ring. Kept as the legacy port(1)=1 wiring only (DSP54_FIQ0OUT, default OFF). The real DSP->MCU
    // ring delivery is an open gap (the producer/scheduler that posts MDIRCV is dormant at idle).
    // CORRECTED 2026-06-10: the enqueue's signal `portw *(0x8),pa1` @0x3807 writes a SCRATCH
    // cell (don't-care value; the `ld #1,a` before it is the enqueue's return value, not the
    // port value — observed live value 0x0000). So the pa1 WRITE EVENT itself is the doorbell
    // line: any DSP port1 write raises the DSP->MCU interrupt and the MCU's FIQ0 handler
    // drains MDIRCV head->tail (empty ring = benign wake, e.g. the 0x9077/0x395B status
    // writes). Trigger on the event, not the value.
    if (pa == 0x01 && bc) {
        static int f0_on = -1;
        if (f0_on < 0) { const char *e = getenv("DSP54_FIQ0OUT"); f0_on = (e && *e) ? atoi(e) : 0; }
        // mode 1 = every pa1 write; mode 2 = only the MDIRCV enqueue signal (PC 0x3807) —
        // A/B for whether the boot-time status writes (0x9077/0x395B) raise spurious FIQ0s.
        if (f0_on == 1 || (f0_on == 2 && dsp54_diag_pc() == 0x3807)) {
            if (svc_irq.raise_fiq)                             // FIQ0: DSP pa1 doorbell
                svc_irq.raise_fiq(svc_irq.ctx, 0);
            if (g_log) { static unsigned n; if (++n <= 16)
                fprintf(stderr, "[dsp54] FIQ0-OUT #%u: DSP port(1) write (val=0x%04X) -> FIQ0\n", n, val); }
        }
    }
    // ASYMMETRIC mailbox test (DSP54_PORT{1,2}WADDR): some MAD2 mailbox HW latches port READS
    // and port WRITES to DIFFERENT MCU addresses (cmd-in vs status-out). If set, ALSO write the
    // port value to the write-address (e.g. the firmware's version slots 0x10004/0x10006).
    if (pa == 0x02 && bc && g_port2_waddr) mcu_set_word(svc_mem, g_port2_waddr, val);
    if (pa == 0x01 && bc && g_port1_waddr) mcu_set_word(svc_mem, g_port1_waddr, val);
    /* Record after every existing port side effect, so RX enable and p0F arm
     * state are post-transition facts.  The default path is one cached flag
     * test; the PC/PA filter only runs in the opt-in diagnostic capture. */
    if (g_hot_env.port040b_trace && port040b_trace_low_rate_pa(pa))
        port040b_trace(now, pa, val);
    ctsi_rx_edge_ledger_port(now, svc_rf, 1, pa, val);
    if (pa == 0x0Fu) {
        Dsp54A5P0fWriteEvent event = {
            .machine_token = (uintptr_t)bc,
            .dsp_step = now.dsp_steps,
            .port = pa,
            .old_word = ctsi_candidate_p0f_old_word,
            .new_word = val,
            .active_word_before = ctsi_candidate_p0f_old_active_word,
            .active_word_after = bc ? bc->ctsi_port0f_active_value : 0u,
            .deadline_before = ctsi_candidate_p0f_old_deadline,
            .deadline_after = g_slottimer_deadline,
            .generation_before = ctsi_candidate_p0f_old_generation,
            .generation_after = g_ctsi_port0f_generation,
            .protocol = svc_radio.dsp_image_protocol,
            .board_topology = svc_radio.rf_topology,
            .writer_pc_available = (uint8_t)(writer_pc_available != 0),
            .writer_pc = writer_pc,
        };
        dsp54_a5_p0f_contract_port_write(&event);
    }
    /* Unknown-profile catcher (default off): a P04/P0F programming that
     * matches no known RX producer halts with a dump — mode/descriptor
     * included — instead of being silently served live air. */
    if (!timed_output_selected && (pa == 0x04u || pa == 0x0Fu) &&
        ctsi_unknown_profile_halt_armed() &&
        !ctsi_rx_profile_known())
        ctsi_unknown_profile_halt(now, pa == 0x04u ? "p04" : "p0f", val);
}
