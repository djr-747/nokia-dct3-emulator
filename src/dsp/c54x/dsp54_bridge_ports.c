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
    return bc && dsp54_bridge_rom4_selected(
        bc->selected_image_protocol, bc->selected_image_protocol_valid);
}

void dsp54_bridge_trace_pa1(
    Dsp54BridgeCtx *bc, Dsp54MachineStamp now, Dsp54RfCounterP01Cause cause,
    uint16_t previous, uint16_t input, const DspFiqAckEvent *ack)
{
    hot_env_lazy();
    if (!g_hot_env.ctsi_port0f_trace)
        return;
    Dsp54RfCounterRequestDetail detail = {
        .mask = bc->requests.mask, .mask_valid = bc->requests.mask_valid
    };
    if (ack) {
        detail.fiq_ack_valid = 1u;
        detail.fiq_written_mask = ack->written_mask;
        detail.fiq_cleared_mask = ack->cleared_mask;
    }
    dsp54_bridge_rf_counter_trace_p01(
        &bc->rf_frame_counter, dsp54_bridge_counter_stamp(bc, now),
        cause, 0u, previous, input, bc->requests.pending, 1, &detail);
}

int dsp54_bridge_requests_selected(const Dsp54BridgeCtx *ctx)
{
    /* The accessory and timed-output extension. */
    return dsp54_bridge_timed_output_selected(ctx);
}

int dsp54_bridge_request_ports_independent(const Dsp54BridgeCtx *ctx)
{
    return ctsi_frame_counter_selected(ctx);
}

/* The early part reads back only the low fourteen PA2 bits. This
 * affects the visible mask width, independently of interrupt routing. */
uint16_t dsp54_bridge_pa2_mask(const Dsp54BridgeCtx *ctx)
{
    return ctsi_rom4_profile_selected(ctx) ? 0x3FFFu : UINT16_MAX;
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

void dsp54_bridge_requests_write_pa2(Dsp54BridgeCtx *ctx, uint16_t mask)
{
    if (dsp54_bridge_request_ports_independent(ctx)) {
        ctx->cmdlevel_sample_current = false;
        mask &= dsp54_bridge_pa2_mask(ctx);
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
    return dsp54_bridge_requests_state_ack(&ctx->requests, acknowledge_bits);
}

void dsp54_bridge_requests_mcu_fiq_ack(Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      const DspFiqAckEvent *event)
{
    if (!dsp54_bridge_request_ports_independent(ctx) || !event)
        return;
    uint16_t messages = event->written_mask & DSP54_REQUEST_MESSAGES;
    if (!messages)
        return;

    /* A write of one acknowledges the ARM latch and sets the matching
     * PA1 request. Repeated writes coalesce while that bit is pending. */
    uint16_t previous = dsp54_bridge_requests_assert(ctx, now, messages);
    dsp54_bridge_trace_pa1(ctx, now, DSP54_RF_COUNTER_P01_CAUSE_MCU_FIQ_ACK_STROBE,
                           previous, event->written_mask, event);

    /* The latch is independent of core run/hold state. Dispatch only when
     * this backend context is the active bridge; a held core retains the
     * request for its ordinary next CMDLEVEL evaluation. */
    if (ctx == dsp54_bridge_active_ctx())
        cmdlevel_eval();
}

void dsp54_bridge_requests_timed_output_complete(Dsp54BridgeCtx *ctx,
                                           Dsp54MachineStamp now)
{
    if (!dsp54_bridge_requests_selected(ctx))
        return;
    uint16_t previous = dsp54_bridge_requests_assert(ctx, now, 0x1000u);
    dsp54_bridge_trace_pa1(ctx, now, DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE,
                           previous, 0x1000u, NULL);
    if (ctx == dsp54_bridge_active_ctx())
        cmdlevel_eval();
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

/* The ROM4 scheduler requires unchanged queue data and a current sample
 * of all three interrupt inputs before skipping an idle slice. */
bool dsp54_legacy_requests_quiet(const Dsp54BridgeCtx *bridge,
                                 const MdiCursorSnapshot *sample)
{
    if (!bridge->cmdlevel_sample_current || !sample || !sample->valid ||
        !bridge->mdi_post_seen ||
        sample->snd_tail != bridge->mdi_post_tail ||
        sample->snd_head != bridge->sem.ring_fiq_snd ||
        sample->rcv_tail != bridge->sem.ring_fiq_rcv)
        return false;
    uint16_t requests = dsp54_bridge_requests_read_pa1(bridge);
    bool high = (requests & (uint16_t)~bridge->requests.mask & HOSTCMD_DISPATCH_MASK) != 0;
    if (bridge->requests.line == DSP54_REQUEST_LINE_UNKNOWN)
        return false;
    return high == (bridge->requests.line == DSP54_REQUEST_LINE_HIGH);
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

/* The interrupt flags belong to the CPU. Acknowledging an IFR bit
 * while its input stays high must not reissue the interrupt. The
 * peripheral remembers its own inputs across CPU resets and snapshots. */
static void deliver_request(int vector, Dsp54BridgeRequestEdge edge)
{
    if (edge != DSP54_REQUEST_EDGE_NONE) {
        ++g_cmdlevel_edges;
        dsp54_host_interrupt_evidence(g_dsp, vector, edge);
    }
}

void cmdlevel_eval(void)
{
    if (!g_dsp || !g_dsp_run || g_bc->cmdlevel_sample_current ||
        !dsp54_bridge_request_ports_independent(g_bc))
        return;

    Dsp54BridgeRequestEdges edges = dsp54_bridge_requests_sample(
        &g_bc->requests, HOSTCMD_DISPATCH_MASK);
    g_bc->cmdlevel_sample_current = true;
    deliver_request(17, edges.int1);
    deliver_request(18, edges.int2);
    deliver_request(24, edges.vec24);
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
                                 g_bc ? g_bc->rf_frame_counter.fine_deadline : 0,
                                 g_bc ? g_bc->frame_tick_next : 0,
                                 g_bc ? g_bc->rx_frame_next : 0,
                                 g_bc ? g_bc->sch_frame_origin : 0,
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
    /* P10 samples coarse rollovers without disturbing the phase. */
    if (pa == 0x10) {
        hot_env_lazy();
        rv = ctsi_port10_return_value(now);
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
                    "pc=%04x rv=%04x mode=%04x desc=%04x "
                    "local=%04x/t3=%04x phase=%04x idx=%04x limit=%04x "
                    "saved=%04x sched=%04x cb=%04x "
                    "deadline=%llu p0e=%u\n",
                    ++g_ctsi_port10_trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    g_dsp ? st.pc : 0u, rv,
                    mode, desc, local_fn, local_t3,
                    phase, idx, limit, saved, sched_time, callback_state,
                    (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
                    g_bc->rf_frame_counter.counter.top);
        }
    }
    /* ROM5/6 read the hardware programming latch, including the phase-wrap
     * period. Other profiles and explicit diagnostics keep their own rules. */
    if (pa == 0x0Eu) {
        hot_env_lazy();
        rv = bc->rf_frame_counter.counter.top;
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
                "pc=%04x rv=%04x p0d=%04x p10=%04x "
                "corr06d7=%04x sample06e9=%04x saved1977=%04x "
                "op0217ad=%04x sched1933=%04x event091f=%04x "
                "mode=%04x desc=%04x idx=%04x limit=%04x state=%04x "
                "local=%04x/%04x/%04x/%04x p0f_gen=%llu p0f_deadline=%llu "
                "epoch_gen=%llu air=%u/%u/%c ifr=%04x imr=%04x st_ifr_known=%04x\n",
                ++g_ctsi_port0e_read_trace_n,
                (unsigned long long)svc_clk.rtc_mono,
                (unsigned long long)g_host_cycle,
                (unsigned long long)svc_clk.dsp_steps,
                g_dsp ? st.pc : 0u, rv,
                ctsi_fine_sample(now), ctsi_port10_return_value(now),
                corr06d7, sample06e9, saved1977, timing17ad,
                sched1933, event091f,
                mode, desc, idx, limit, state,
                dsp54_diag_data_peek(g_dsp, 0x0913u),
                dsp54_diag_data_peek(g_dsp, 0x0914u),
                dsp54_diag_data_peek(g_dsp, 0x0915u),
                dsp54_diag_data_peek(g_dsp, 0x0916u),
                (unsigned long long)g_ctsi_port0f_generation,
                (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
                (unsigned long long)g_rf_sync_generation,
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
                            (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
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
        rv = status == DSP54_RF_COUNTER_OK ? count : 0u;
    }
    else if (pa == 0x0Du) {
        /* No phase-register contract for ROM3 or an unbound image. */
        rv = 0u;
        if (bc)
            dsp54_bridge_rf_counter_unbound_read(
                &bc->rf_frame_counter,
                dsp54_bridge_counter_stamp(bc, now));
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
    else if ((pa == 0x0fu || pa == 0x11u || pa == 0x12u) &&
             ctsi_frame_counter_selected(bc)) {
        /* These programming ports drive live PA1 on the read bus.
         * Only a PA1 transaction participates in the SCH handshake. */
        rv = dsp54_bridge_requests_read_pa1(bc);
    }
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

    dsp54_ports_trace_port040b(++g_port040b_trace_n, kind,
                                 now.mono_cycles, g_host_cycle, now.dsp_steps,
                                 pc, pa, val,
                                 port040b_static_repeat_after(pc),
                                 g_rxstream_on, mode, desc, idx, limit, state,
                                 local_fn, local_slot, local_phase,
                                 g_bc->rf_frame_counter.counter.top,
                                 g_bc->rf_frame_counter.compare,
                                 g_ctsi_port0f_generation,
                                 g_bc->rf_frame_counter.fine_deadline,
                                 ctsi_fine_sample(now), ctsi_port10_return_value(now),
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
    uint64_t p0f_old_deadline = g_bc->rf_frame_counter.fine_deadline;
    uint64_t p0f_old_generation = g_ctsi_port0f_generation;
    uint16_t p0f_old_word = g_bc->rf_frame_counter.compare;
    uint64_t rx_edge_rf_before = g_rf_block_next;
    uint16_t p03_old = g_port3_latch;
    uint16_t p04_old = g_port4_latch;
    CobbaRfContractState alignment_before;
    int alignment_before_valid = 0;
    int p27_tx_event;
    int frame_counter_selected = ctsi_frame_counter_selected(bc);
    int timed_output_selected = dsp54_bridge_timed_output_selected(bc);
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
    Dsp54RfCounterEqualityPolicy counter_policy = DSP54_RF_COUNTER_INCLUDE_CURRENT;
    if (frame_counter_selected && pa >= 0x0du && pa <= 0x0fu) {
        /* One 14-bit phase bus. B13, M2.width and M2.fbits cover
         * the load, inclusive top and absolute compare aliases. */
        val &= 0x3fffu;
        counter_policy = dsp54_bridge_counter_write_policy(bc, now);
    }
    if (frame_counter_selected && pa >= 0x10u && pa <= 0x12u)
        dsp54_bridge_coarse_write(bc, now, pa, val);
    if (pa == 0x0Du && (frame_counter_selected || pa09_topology)) {
        Dsp54RfCounterStatus status;
        status = dsp54_bridge_rf_counter_write_load(
            &bc->rf_frame_counter, val, svc_clk.rtc_mono);
        if (status != DSP54_RF_COUNTER_OK)
            dsp54_bridge_rf_counter_reject(
                &bc->rf_frame_counter,
                dsp54_bridge_counter_stamp(bc, now),
                DSP54_RF_COUNTER_OP_LOAD, val, status);
        if (frame_counter_selected && status == DSP54_RF_COUNTER_OK)
            dsp54_bridge_counter_schedule(
                bc, now, counter_policy, DSP54_RF_COUNTER_OP_LOAD, val);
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
        if (ctsi_rom4_profile_selected(bc) && svc_rf && svc_rf->radio.on &&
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
        uint64_t scale = GSM_QS_PER_MCU_CYCLE;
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
                g_bc->rf_frame_counter.compare,
                g_bc->ctsi_rx_compare_selected);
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
            int completed_phase_capture =
                ctsi_rx_frame_hold_begin(
                    g_port4_latch, g_bc->rf_frame_counter.compare,
                    g_bc->ctsi_rx_compare_selected != 0u);
            if (sweep_complete && g_bc->ctsi_rx_capture_selected) {
                g_bc->ctsi_rx_capture_selected = 0;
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
                if (committed) {
                    g_bc->ctsi_rx_capture_selected = 1;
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
                    "p04=%04x p0f=%04x rx=%u/%u "
                    "p29=sweep:%04x/image:%04x/capture:%04x\n",
                    (unsigned long long)svc_clk.rtc_mono, p03_old, val, p04_old,
                    g_bc->rf_frame_counter.compare,
                    (unsigned)g_bc->ctsi_rx_compare_selected,
                    (unsigned)g_bc->ctsi_rx_capture_selected,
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
    /* The inclusive P0E top drives both the fine counter and frame cadence. */
    if (pa == 0x0Eu) {
        const uint16_t old_top = bc->rf_frame_counter.counter.top;
        if (frame_counter_selected || pa09_topology) {
            const uint32_t epoch = bc->rf_frame_counter.counter.epoch_generation;
            const Dsp54RfCounterStatus status = dsp54_bridge_rf_counter_write_top(
                &bc->rf_frame_counter, val, svc_clk.rtc_mono);
            if (status != DSP54_RF_COUNTER_OK) {
                dsp54_bridge_rf_counter_reject(&bc->rf_frame_counter,
                    dsp54_bridge_counter_stamp(bc, now),
                    DSP54_RF_COUNTER_OP_TOP, val, status);
            } else {
                if (frame_counter_selected) {
                    dsp54_bridge_counter_schedule(
                        bc, now, counter_policy, DSP54_RF_COUNTER_OP_TOP, val);
                    dsp54_bridge_timed_output_counter_reprogrammed(
                        bc, now, g_host_cycle);
                }
                if (pa09_scheduler && epoch != bc->rf_frame_counter.counter.epoch_generation)
                    dsp54_bridge_pa09_probe_counter_reprogrammed(
                        bc, now, g_host_cycle);
            }
        }
        hot_env_lazy();
        if (g_hot_env.ctsi_port0e_trace && g_ctsi_port0e_trace_n < 128u &&
            ctsi_trace_window_matches()) {
            Dsp54Status st;
            CobbaRfContractState rf;
            uint16_t mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
            uint16_t desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
            uint16_t idx = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FEu) : 0u;
            uint16_t limit = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x19FFu) : 0u;
            uint16_t state = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x195Bu) : 0u;
            uint16_t corr06d7 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06D7u) : 0u;
            uint16_t sample06e9 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06E9u) : 0u;
            uint16_t saved1977 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1977u) : 0u;
            uint16_t timing17ad = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x17ADu) : 0u;
            uint16_t sched1933 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1933u) : 0u;
            uint16_t event091f = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x091Fu) : 0u;
            uint32_t new_period = dsp54_bridge_frame_period_qs(&bc->rf_frame_counter);
            uint64_t deadline_remaining =
                (bc && g_bc->rf_frame_counter.fine_deadline > svc_clk.rtc_mono)
                ? g_bc->rf_frame_counter.fine_deadline - svc_clk.rtc_mono : 0u;
            memset(&st, 0, sizeof(st));
            memset(&rf, 0, sizeof(rf));
            if (g_dsp)
                dsp54_diag_status(g_dsp, &st);
            dsp54_diag_rf_contract_state(&rf);
            fprintf(stderr,
                    "[dsp54] CTSI-PORT0E-WR #%u rtc=%llu host=%llu dsp=%llu "
                    "pc=%04x val=%04x period=%u p0d=%04x p10=%04x "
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
                    st.pc, val, (unsigned)new_period,
                    ctsi_fine_sample(now), ctsi_port10_return_value(now),
                    (unsigned)(now.mono_cycles % GSM_QS_PER_MCU_CYCLE), old_top,
                    corr06d7, sample06e9, saved1977, timing17ad,
                    sched1933, event091f,
                    g_bc->rf_frame_counter.compare,
                    (unsigned long long)g_ctsi_port0f_generation,
                    (unsigned)bc->rf_frame_counter.compare_armed,
                    (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
                    (unsigned long long)deadline_remaining,
                    (unsigned)(g_bc->rf_frame_counter.fine_deadline % GSM_QS_PER_MCU_CYCLE),
                    (unsigned long long)g_frame_tick_next,
                    (unsigned long long)((bc &&
                        g_frame_tick_next > svc_clk.rtc_mono)
                        ? g_frame_tick_next - svc_clk.rtc_mono : 0u),
                    (unsigned)(g_frame_tick_next % GSM_QS_PER_MCU_CYCLE),
                    mode, desc, idx, limit, state,
                    rf.frame, rf.pos, rf.burst ? rf.burst : '-',
                    (unsigned long long)rf.master_qs,
                    st.imr, st.ifr, st.st1, st.ifr_known);
        }
    }
    /* P12 programming has already updated the coarse comparator. */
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
            memset(&st, 0, sizeof(st));
            dsp54_diag_status(g_dsp, &st);
            dsp54_diag_rf_contract_state(&rf);
            fprintf(stderr,
                    "[dsp54] CTSI-PORT12-WR #%u rtc=%llu host=%llu "
                    "dsp=%llu pc=%04x val=%04x mode=%04x desc=%04x "
                    "idx=%04x/%04x state=%04x local=%04x/%04x/%04x/%04x "
                    "p0e=%04x p0f=%04x p0f_gen=%llu deadline=%llu "
                    "p0d=%04x p10=%04x ifr=%04x imr=%04x st1=%04x air=%u/t3=%u/pos=%u/%c "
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
                    g_bc->rf_frame_counter.counter.top, g_bc->rf_frame_counter.compare,
                    (unsigned long long)g_ctsi_port0f_generation,
                    (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
                    ctsi_fine_sample(now), ctsi_port10_return_value(now), st.ifr, st.imr,
                    st.st1, rf.frame, rf.frame % 51u, rf.pos,
                    rf.burst ? rf.burst : '-',
                    (unsigned long long)rf.master_qs,
                    (unsigned long long)rf.emitted_qs, rf.bts_locked, st.ifr_known);
        }
    }
    /* Observe the raw write before replacing the running compare. */
    if (pa == 0x0Fu) {
        dsp54_rach_tx_p0f_observe(
            g_bc, val, (bc ? svc_clk.rtc_mono : g_host_cycle));
        g_ctsi_port0f_generation++;
        if (frame_counter_selected) {
            dsp54_bridge_rf_counter_write_compare(&bc->rf_frame_counter, val);
            if (ctsi_rom4_profile_selected(bc))
                bc->ctsi_rx_compare_selected =
                    bc->ctsi_rx_capture_selected && val &&
                    val <= bc->rf_frame_counter.counter.top;
            dsp54_bridge_counter_schedule(
                bc, now, counter_policy, DSP54_RF_COUNTER_OP_COMPARE, val);
        }
        hot_env_lazy();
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
            uint16_t p1 = dsp54_bridge_requests_read_pa1(bc);
            uint16_t corr06d7 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06D7u) : 0u;
            uint16_t sample06e9 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x06E9u) : 0u;
            uint16_t timing17ad = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x17ADu) : 0u;
            uint16_t sched1933 = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x1933u) : 0u;
            uint16_t event091f = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x091Fu) : 0u;
            fprintf(stderr,
                    "[dsp54] CTSI-PORT0F-WR #%u rtc=%llu host=%llu dsp=%llu "
                    "pc=%04x val=%04x p0d=%04x p10=%04x old_deadline=%llu "
                    "corr06d7=%04x sample06e9=%04x saved1977=%04x "
                    "op0217ad=%04x sched1933=%04x event091f=%04x "
                    "mode=%04x desc=%04x idx=%04x limit=%04x 195b=%04x "
                    "194e=%04x saved=%04x p1=%04x\n",
                    ++*trace_n,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.dsp_steps,
                    g_dsp ? dsp54_diag_pc() : 0u, val, ctsi_fine_sample(now),
                    ctsi_port10_return_value(now), (unsigned long long)p0f_old_deadline,
                    corr06d7, sample06e9, saved, timing17ad,
                    sched1933, event091f,
                    mode, desc, idx, limit, state, cb, saved, p1);
        }
port0f_trace_done:;
    }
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
            if (capture_terminal)
                g_bc->ctsi_rx_capture_selected = 1;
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
            if (old != g_rxstream_on)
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
                        "local=%04x/%04x/%04x/%04x p0d=%04x p10=%04x "
                        "epoch_gen=%llu p0f_gen=%llu p0f_deadline=%llu "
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
                        ctsi_fine_sample(now), ctsi_port10_return_value(now),
                        (unsigned long long)g_rf_sync_generation,
                        (unsigned long long)g_ctsi_port0f_generation,
                        (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
                        dsp54_diag_data_peek(g_dsp, 0x19FEu),
                        dsp54_diag_data_peek(g_dsp, 0x19FFu),
                        dsp54_diag_data_peek(g_dsp, 0x195Bu),
                        rx_st.ifr, rx_st.imr, rx_st.ifr_known);
            }
            if (alignment_before_valid) {
                CobbaRfContractState alignment_after;
                uint64_t scale = GSM_QS_PER_MCU_CYCLE;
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
                g_bc->rf_frame_counter.compare,
                bc ? svc_clk.rtc_mono : 0u,
                rx_edge_rf_before, g_rf_block_next);
            p0000_window_p03(
                now, svc_rf, p03_old, val, p04_old,
                g_bc->rf_frame_counter.compare,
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
        /* PA2 gates requests without acknowledging PA1 or clearing IFR. */
        cmdlevel_eval();   // mask changed: the ISR's ack + exit pulse-restore re-edge here
    }
    /* PA1 writes acknowledge peripheral requests. Bits 0 and 1 also
     * signal the matching ARM FIQ, independently of PA2 and ARM masks. */
    if (pa == 0x01 && bc && !g_dsp) {
        mcu_set_word(svc_mem, g_port1_addr, val);
    } else if (pa == 0x01 && bc && !dsp54_bridge_request_ports_independent(bc)) {
        /* Uncharacterised images retain the HPI-backed W1C register. */
        uint16_t pending = dsp54_hpi_read(g_dsp, g_port1_addr);
        uint16_t clear = val & HOSTCMD_DISPATCH_MASK;
        if (pending & clear)
            dsp54_hpi_write_origin(g_dsp, g_port1_addr, pending & ~clear, DSP54_HPI_ORIGIN_DSP);
    } else if (pa == 0x01 && bc) {
        uint16_t clr = val & HOSTCMD_DISPATCH_MASK;
        uint16_t req = dsp54_bridge_requests_ack(bc, clr);
        if (req & clr & DSP54_ACCIF_P1_RX)
            dsp54_accessory_ack_rx(&bc->accessory, dsp54_bridge_accif_baud(bc),
                                   svc_clk.rtc_mono);
        if (svc_irq.raise_fiq) {
            if (clr & 1u)
                svc_irq.raise_fiq(svc_irq.ctx, 0u);
            if (clr & 2u)
                svc_irq.raise_fiq(svc_irq.ctx, 1u);
        }
        if (clr)
            dsp54_bridge_trace_pa1(bc, now, DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK,
                                   req, val, NULL);
        cmdlevel_eval();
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
            .old_word = p0f_old_word,
            .new_word = val,
            .active_word_before = p0f_old_word,
            .active_word_after = bc ? bc->rf_frame_counter.compare : 0u,
            .deadline_before = p0f_old_deadline,
            .deadline_after = g_bc->rf_frame_counter.fine_deadline,
            .generation_before = p0f_old_generation,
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
