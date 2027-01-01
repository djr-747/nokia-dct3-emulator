/* C54x I/O ports, interrupt requests and peripheral dispatch. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_tick.h"
#include "dsp54_bridge_rf_edge.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp54_bridge_rx.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_bridge_port_ledger.h"
#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp/host/dsp54_irq_contract_trace.h"
#include "gsm/radio/clocks.h"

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

static const Dsp54BridgeRequests *pa1_request_port(const Dsp54BridgeCtx *bridge)
{
    return dsp54_bridge_request_ports_independent(bridge) ? &bridge->requests : NULL;
}

uint16_t dsp54_bridge_requests_read_pa1(const Dsp54BridgeCtx *ctx)
{
    return dsp54_bridge_requests_state_read_pa1(pa1_request_port(ctx));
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

static Dsp54CtsiTrace ctsi_trace_point(const Dsp54BridgeCtx *bridge,
                                        Dsp54MachineStamp now)
{
    return (Dsp54CtsiTrace){
        .dsp = bridge->dsp, .counter = &bridge->rf_frame_counter, .now = now,
        .host_cycle = bridge->sem.host_cycle,
        .generation = bridge->sem.ctsi_port0f_generation
    };
}

void cmdlevel_eval(void)
{
    Dsp54BridgeCtx *ctx = g_bc;
    if (!ctx || !ctx->dsp || !ctx->dsp_run || ctx->cmdlevel_sample_current ||
        !dsp54_bridge_request_ports_independent(ctx))
        return;
    ctx->cmdlevel_sample_current = true;
    dsp54_bridge_irq_deliver(ctx->dsp, &ctx->requests, &ctx->trace.cmdlevel_edges);
}

static Dsp54PortSample port_sample(const Dsp54BridgeCtx *bc, Dsp54MachineStamp now)
{
    return (Dsp54PortSample){
        .core = bc->dsp, .counter = &bc->rf_frame_counter, .now = now,
        .host_cycle = bc->sem.host_cycle, .frame_tick_next = bc->frame_tick_next,
        .rx_frame_next = bc->rx_frame_next, .sch_frame_origin = bc->sch_frame_origin,
        .compare_generation = bc->sem.ctsi_port0f_generation, .rxstream_on = bc->sem.rxstream_on
    };
}

static void portledger_emit(const Dsp54BridgeCtx *bc, Dsp54MachineStamp now, uint16_t pa, char dir,
                            uint16_t val, int writer_pc_available, uint16_t writer_pc)
{
    Dsp54PortTrace *trace = &g_hot_env.port_trace;
    if (dsp54_port_ledger_accept(trace, bc->sem.host_cycle, pa)) {
        const Dsp54PortSample sample = port_sample(bc, now);
        dsp54_ledger_record(&sample, pa, dir, val, writer_pc_available, writer_pc,
                            trace->include_pc);
    }
}

static void port040b_trace(Dsp54BridgeCtx *bc, Dsp54MachineStamp now, uint16_t pa, uint16_t val)
{
    const Dsp54PortSample sample = port_sample(bc, now);
    dsp54_setup_record(&sample, pa, val, &g_hot_env.port_trace, &bc->trace.port040b_trace_n);
}

static uint16_t read_samples(Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                             CobbaRfSampleObserverContext *rf_observer,
                             Dsp54MachineStamp now)
{
    Dsp54RfRuntime *radio = bc->sem.rf_runtime;
    const Dsp54RxPort port = {
        .bridge = bc, .core = bc->dsp, .owner = owner, .now = now,
        .host_cycle = bc->sem.host_cycle,
        .readout_armed = &bc->sem.rf_capture_readout_armed,
        .streaming = bc->sem.rxstream_on != 0,
        .setup_image = g_hot_env.rf_capture_p03_setup_image,
        .setup32 = g_hot_env.rf_capture_setup32,
        .conjugation = radio ? &radio->rx_conjugation : NULL,
        .log = &bc->trace.policy.ports, .history = &bc->trace.readout,
        .source_trace = g_hot_env.port_trace.p27_source,
        .compare_generation = bc->sem.ctsi_port0f_generation,
        .compare_deadline = bc->rf_frame_counter.fine_deadline
    };
    return dsp54_rx_port_read(&port, rf_observer);
}

/* PA1 exposes the same latch as the interrupt sampler. Only a PA1
 * transaction can commit the captured SCH on the MDISND handshake.
 * P0F/P11/P12 mirror the data without that side effect. */
static uint16_t read_requests(Dsp54BridgeCtx *bc, CobbaRfOwner *owner, Dsp54MachineStamp now)
{
    uint16_t pending = dsp54_bridge_request_ports_independent(bc)
        ? dsp54_bridge_requests_read_pa1(bc) : dsp54_hpi_read(bc->dsp, DSP54_HPI_PA1);
    if ((pending & 0x0002u) && bc->rx.epoch == FCCH_EPOCH_CAPTURED &&
        ctsi_sch_epoch_commit(now, owner, bc->rx.origin_qs))
        bc->rx.epoch = FCCH_EPOCH_LOCKED;
    return pending;
}

static uint16_t read_device(Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                            CobbaRfSampleObserverContext *rf_observer,
                            Dsp54MachineStamp now, uint16_t pa)
{
    /* Publish a due P04 measurement before sampling the bus. */
    if (bc->meas_engine.armed)
        cobba_meas_engine_drain(bc, (uint32_t)dsp54_elapsed_cycles(bc->dsp));
    uint16_t value = 0u;
    switch (pa) {
    case 0x00:
        return bc->sem.port0_latch;
    case 0x01:
        return read_requests(bc, owner, now);
    case 0x02:
        if (!dsp54_bridge_request_ports_independent(bc))
            return dsp54_hpi_read(bc->dsp, DSP54_HPI_PA2);
        if (!dsp54_bridge_requests_read_pa2(bc, now, &value))
            dsp54_diag_irq_contract_terminate();
        return value;
    case 0x03:
        /* The P0F completion edge clears transfer-active before close. */
        return bc->port3_latch;
    case 0x0C:
        return bc->port0c_latch & 0x003Cu;
    case 0x0D:
        if (ctsi_frame_counter_selected(bc))
            return dsp54_bridge_phase_read(bc, now.mono_cycles);
        dsp54_bridge_rf_counter_unbound_read(&bc->rf_frame_counter,
                                             dsp54_bridge_counter_stamp(bc, now));
        return 0u;
    case 0x0E:
        return bc->rf_frame_counter.counter.top;
    case 0x0F:
    case 0x11:
    case 0x12:
        return dsp54_bridge_requests_read_pa1(bc);
    case 0x10:
        return ctsi_port10_return_value(now);
    case 0x13:
        return bc->port13_latch & 0x000Fu;
    case DSP54_ACCIF_PINS:
        return dsp54_bridge_uses_ironx(bc) && bc->accessory.ir_shutdown ?
               DSP54_ACCIF_IRONX : 0u;
    case 0x27:
        return read_samples(bc, owner, rf_observer, now);
    case 0x2D:
    case 0x38:
    case 0x39:
    case 0x3A:
    case 0x3B:
        return dsp54_bridge_cobba_read(bc, pa);
    case DSP54_ACCIF_RX_PORT:
        dsp54_accessory_read(&bc->accessory, dsp54_bridge_accif_baud(bc), &value);
        return value;
    case DSP54_ACCIF_CONTROL:
        return dsp54_accessory_control_read(&bc->accessory);
    default:
        return 0u;
    }
}

static void trace_register_read(Dsp54BridgeCtx *bc, Dsp54MachineStamp now,
                                uint16_t pa, uint16_t value)
{
    Dsp54BridgeTrace *trace = &bc->trace;
    if (pa == 0x2Du && g_hot_env.cobba && trace->policy.ports.cobbalog)
        dsp54_trace_cobba_read(bc->cobba_regs.addr & (COBBA_NREG - 1u), value, dsp54_diag_pc());
    if (pa == 0x03u && g_hot_env.ctsi_p03_completion_trace &&
        now.dsp_steps >= 135000000u && trace->p03_reads < 8192u)
        dsp54_trace_rx_read(++trace->p03_reads, dsp54_diag_pc(), value,
                            now.mono_cycles, now.dsp_steps);
    if (pa >= 0x0Eu && pa <= 0x15u)
        dsp54_ctsi_trace_read(ctsi_trace_point(bc, now), &trace->ctsi,
                              pa, value, bc->sem.rf_sync_generation);
}

/* Read the device exactly once, then notify subscribers. */
static inline __attribute__((always_inline))
uint16_t read_port(void *opaque, uint16_t pa, bool observed)
{
    if (pa >= 0x0100u)
        return 0;
    /* The port token may be the bridge or a caller-owned monitor binding. */
    CobbaRfSampleObserverContext *rf_observer = NULL;
    Dsp54BridgeCtx *bc = dsp54_rf_monitor_bridge_from_opaque(opaque, &rf_observer);
    if (!bc)
        return 0;
    const DspClock clock = bc->tick_svc.clock;
    const Dsp54MachineStamp now = { clock.rtc_mono, clock.dsp_steps };
    CobbaRfOwner scratch;
    CobbaRfOwner *owner = observed || pa == 0x01u || pa == 0x27u ?
        dsp54_port_radio_owner(bc, &scratch) : NULL;
    const uint16_t rv = read_device(bc, owner, rf_observer, now, pa);
    if (observed) {
        trace_register_read(bc, now, pa, rv);
        if (bc->trace.policy.ports.log)
            dsp54_port_log_read(pa, rv);
        dsp54_diag_commlog_portr(now.dsp_steps, pa, rv);
        portledger_emit(bc, now, pa, 'R', rv, 0, 0u);
        p29trace_emit(now, owner, 'R', pa, rv);
    }
    return rv;
}

uint16_t c54x_port_read(void *opaque, uint16_t pa)
{
    return read_port(opaque, pa, false);
}

uint16_t dsp54_observed_port_read(void *opaque, uint16_t pa)
{
    return read_port(opaque, pa, true);
}

static Dsp54RxEdge rx_edge(const Dsp54BridgeCtx *bc, Dsp54MachineStamp now)
{
    return (Dsp54RxEdge){
        .rtc = now.mono_cycles, .steps = now.dsp_steps,
        .qs = now.mono_cycles / GSM_QS_PER_MCU_CYCLE,
        .p03 = bc->port3_latch, .p04 = bc->port4_latch
    };
}

/* The P0F observer needs both sides of the same compare write. */
typedef struct {
    Dsp54MachineStamp now;
    uint64_t deadline, generation;
    uint16_t word, pc, top;
    bool timed, has_pc;
} PortWrite;

static void write_gate(Dsp54BridgeCtx *bc, CobbaRfOwner *owner, const PortWrite *write,
                       uint16_t val, const CobbaRfContractState *p03_before)
{
    const Dsp54MachineStamp now = write->now;
    const uint16_t p03_old = bc->port3_latch, p04_old = bc->port4_latch;
    bc->port3_latch = val;
    const bool closing = (p03_old & 1u) && !(val & 1u);
    const bool enabled = owner->radio && cobba_rf_enabled(owner);
    if (closing && enabled) {
        Dsp54RxClose close = dsp54_rx_close(&bc->rx, now.mono_cycles / GSM_QS_PER_MCU_CYCLE,
                                             bc->port4_latch, bc->rf_frame_counter.compare);
        if (close.refining && g_hot_env.ctsi_fcch_epoch_trace &&
            (close.terminal || bc->trace.fcch_sweeps++ < 512u))
            dsp54_trace_rx_refinement(rx_edge(bc, now), p03_old, close.complete,
                                      close.terminal, bc->rx.origin_qs, bc->rx.epoch);
        if (close.released && g_hot_env.ctsi_p29_sweep_trace)
            dsp54_trace_rx_release(rx_edge(bc, now));
    }
    /* The falling edge consumes this profile even with the radio detached. */
    if (closing) {
        if (!write->timed && g_hot_env.ctsi_p03_close_trace &&
            now.dsp_steps >= g_hot_env.ctsi_p03_close_trace_after &&
            bc->trace.p03_closes < g_hot_env.ctsi_p03_close_trace_max) {
            ++bc->trace.p03_closes;
            dsp54_trace_rx_close(rx_edge(bc, now), p03_old, bc->rf_frame_counter.compare,
                bc->rx.compare_selected, bc->rx.capture_selected, bc->rx.sweep,
                bc->rx.image, bc->rx.capture_step);
        }
        bc->port4_latch = 0u;
    }
    if (!enabled)
        return;
    uint16_t old = bc->sem.rxstream_on;
    bool cleared = dsp54_bridge_rf_write_p03(bc, owner, now, val);
    if (old != bc->sem.rxstream_on && g_hot_env.port_trace.setup)
        port040b_trace(bc, now, 0x03u, val);
    if (old != bc->sem.rxstream_on &&
        (bc->trace.policy.ports.rflog || bc->trace.policy.ports.fcchpairtrace))
        dsp54_rx_trace_stream(ctsi_trace_point(bc, now), bc->sem.rf_sync_generation,
                              old, bc->sem.rxstream_on, cleared);
    if (p03_before) {
        CobbaRfContractState alignment_after;
        uint64_t scale = GSM_QS_PER_MCU_CYCLE;
        if (dsp54_diag_rf_alignment_snapshot(&alignment_after))
            dsp54_diag_rf_alignment_trace_emit(
                bc->sem.rxstream_on ? "p03-open" : "p03-close",
                bc->sem.host_cycle, now.dsp_steps, now.mono_cycles,
                p03_old, val, p04_old, 0u,
                now.mono_cycles / scale,
                bc->rx.origin_qs,
                owner->radio->legacy_rf_rx_window ? 56u : 0u,
                p03_before, &alignment_after);
    }
}

static void write_capture(void *opaque, Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                          const PortWrite *write, uint16_t pa, uint16_t val)
{
    const Dsp54MachineStamp now = write->now;
    if (pa == 0x04u) {
        const uint16_t p04_old = bc->port4_latch;
        bc->port4_latch = val;
        /* Reprogramming an open FIFO to the deferred hunt replaces its
         * current short-block deadline with the pending long compare. */
        if (ctsi_rom4_profile_selected(bc) && owner->radio && owner->radio->on &&
            bc->sem.rxstream_on && bc->rf_block_next && p04_old != val &&
            ctsi_rx_deferred_block_profile_active())
            dsp54_bridge_rf_block_deadline_set(bc, 0u);
        if (!write->timed) {
            if (val != 0x0834u && !ctsi_rom4_profile_selected(bc))
                bc->rf_block_irq_owner = 0u;
            bc->rx.sweep = 0u;
            bc->rx.image = 0u;
        }
    }
    if ((pa == 0x04u && write->timed) || !owner->radio || !cobba_rf_enabled(owner))
        return;
    const Dsp54RxCapture capture = {
        .bridge = bc, .core = bc->dsp, .owner = owner, .sequence = &bc->rx,
        .readout_armed = &bc->sem.rf_capture_readout_armed,
        .now = now, .host_cycle = bc->sem.host_cycle,
        .gate = bc->port3_latch, .profile = bc->port4_latch
    };
    if (pa == 0x29u) {
        dsp54_rx_advance(&capture, val);
    } else {
        const GsmRadioCaptureGeometry geometry = dsp54_rf_p04_geometry(
            bc->tick_svc.radio.dsp_image_protocol, val, bc->tick_svc.radio.rf_topology,
            owner->bts_locked && *owner->bts_locked && !owner->radio->rx_assignment.valid);
        CobbaRfSampleObserverContext *monitor = NULL;
        if (dsp54_diag_private_observation_enabled() &&
            dsp54_rf_monitor_bridge_from_opaque(opaque, &monitor) != bc)
            monitor = NULL;
        dsp54_rx_latch(&capture, geometry, monitor);
    }
}

static inline __attribute__((always_inline))
uint16_t write_devices(void *opaque, Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                       const PortWrite *write, uint16_t pa, uint16_t val,
                       const CobbaRfContractState *p03_before, bool observed)
{
    const Dsp54MachineStamp now = write->now;
    const bool staged = dsp54_timed_output_port(pa) &&
        dsp54_bridge_timed_output_port_write(bc, pa, val, now, bc->sem.host_cycle);
    if (pa >= 0x0Du && pa <= 0x12u)
        return dsp54_bridge_timer_write(bc, owner, now, pa, val);
    switch (pa) {
    case 0x00:
        bc->sem.port0_latch = val;
        break;
    case 0x03:
        write_gate(bc, owner, write, val, p03_before);
        break;
    case 0x04:
    case 0x29:
        write_capture(opaque, bc, owner, write, pa, val);
        break;
    case DSP54_ACCIF_GENOUT:
        bc->port0c_latch = val & 0x003Cu;
        if (owner->radio && cobba_rf_enabled(owner))
            dsp54_rf_synth_port_write(bc, pa, val);
        dsp54_bridge_irda_pins(bc, pa, val);
        break;
    case 0x13:
        bc->port13_latch = val & 0x000Fu;
        break;
    case DSP54_ACCIF_PINS:
        dsp54_bridge_irda_pins(bc, pa, val);
        break;
    case 0x21:
        /* Control words. Only the codec grid supplies PCM samples. */
        dsp54_diag_voice_dac(now.mono_cycles, now.dsp_steps, val);
        break;
    case DSP54_ACCIF_TX_PORT:
        dsp54_accessory_write(&bc->accessory, dsp54_bridge_accif_baud(bc), val, now.mono_cycles);
        break;
    default:
        if (pa != 0x2Cu && pa != 0x2Du && (pa < 0x30u || pa > 0x3Fu)) break;
        if ((pa == 0x31u || pa == 0x32u) && owner->radio && cobba_rf_enabled(owner) &&
            !(staged && dsp54_bridge_plussa_output_selected(bc)))
            dsp54_rf_synth_port_write(bc, pa, val);
        if (pa == DSP54_ACCIF_CONTROL)
            dsp54_accessory_control_write(&bc->accessory, val);
        (observed ? dsp54_observed_cobba_write : dsp54_bridge_cobba_write)(bc, pa, val);
        break;
    }
    return val;
}

static void finish_write(Dsp54BridgeCtx *bc, const PortWrite *write, uint16_t pa, uint16_t val)
{
    const Dsp54MachineStamp now = write->now;
    if (pa == 1u || pa == 2u) {
        const Dsp54IrqPins pins = { bc->dsp, &bc->accessory, &bc->tick_svc.irq };
        dsp54_bridge_irq_write(bc, &pins, now, pa, val);
        return;
    }
    if (pa == 0x0Fu) {
        Dsp54A5P0fWriteEvent event = {
            .machine_token = (uintptr_t)bc,
            .dsp_step = now.dsp_steps,
            .port = pa,
            .old_word = write->word,
            .new_word = val,
            .active_word_before = write->word,
            .active_word_after = bc ? bc->rf_frame_counter.compare : 0u,
            .deadline_before = write->deadline,
            .deadline_after = bc->rf_frame_counter.fine_deadline,
            .generation_before = write->generation,
            .generation_after = bc->sem.ctsi_port0f_generation,
            .protocol = bc->tick_svc.radio.dsp_image_protocol,
            .board_topology = bc->tick_svc.radio.rf_topology,
            .writer_pc_available = (uint8_t)(write->has_pc),
            .writer_pc = write->pc,
        };
        dsp54_a5_p0f_contract_port_write(&event);
    }
    /* Opt-in stop after an unrecognised P04/P0F programming sequence. */
    if (!write->timed && (pa == 0x04u || pa == 0x0Fu) &&
        ctsi_unknown_profile_halt_armed() &&
        !ctsi_rx_profile_known())
        ctsi_unknown_profile_halt(now, pa == 0x04u ? "p04" : "p0f", val);
}

/* Keep the transaction order common. Only the subscribed adapter sees
 * the raw bus word before masking and the accepted word after masking. */
static inline __attribute__((always_inline))
void write_port(void *opaque, Dsp54BridgeCtx *bc, uint16_t pa, uint16_t val,
                int writer_pc_available, uint16_t writer_pc, bool observed)
{
    const DspClock clock = bc->tick_svc.clock;
    const Dsp54MachineStamp now = {clock.rtc_mono, clock.dsp_steps};
    CobbaRfOwner scratch;
    /* Most timer, audio and message writes never touch the radio. */
    const bool radio = pa == 0x03u || pa == 0x04u || pa == 0x09u || pa == 0x0Cu ||
                       pa == 0x0Eu || pa == 0x29u || pa == 0x31u || pa == 0x32u;
    CobbaRfOwner *owner = observed || radio ? dsp54_port_radio_owner(bc, &scratch) : NULL;
    const PortWrite write = {
        .now = now, .timed = (pa == 0x03u || pa == 0x04u || pa == 0x0Fu) &&
                             dsp54_bridge_timed_output_selected(bc),
        .pc = writer_pc, .has_pc = writer_pc_available,
        .top = observed ? bc->rf_frame_counter.counter.top : 0u,
        .deadline = bc->rf_frame_counter.fine_deadline, .word = bc->rf_frame_counter.compare,
        .generation = bc->sem.ctsi_port0f_generation
    };
    CobbaRfContractState alignment;
    const bool align = pa == 0x03u && ((bc->port3_latch ^ val) & 1u) && owner->radio &&
        dsp54_diag_rf_alignment_trace_enabled() && dsp54_diag_rf_alignment_snapshot(&alignment);
    if (observed)
        p27_write_trace_observe(bc, now, pa, val);
    if (pa == 0x27u || pa == 0x21u)
        (void)dsp54_tx_write(dsp54_tx_port(bc), pa, val);
    /* Complete a due result before a new strobe can replace it. */
    uint32_t eng_clock = (uint32_t)dsp54_elapsed_cycles(bc->dsp);
    if (bc->meas_engine.armed)
        cobba_meas_engine_drain(bc, eng_clock);
    if (!(write.timed && pa == 0x04u))
        cobba_meas_engine_on_write(&bc->meas_engine, pa, eng_clock);
    if (pa == 0x09u)
        dsp54_bridge_rf_write_p09(bc, owner, now, val);
    if (observed) {
        portledger_emit(bc, now, pa, 'W', val, writer_pc_available, writer_pc);
        p29trace_emit(now, owner, 'W', pa, val);
        if (bc->trace.policy.ports.log)
            dsp54_port_log_write(pa, val);
    }
    val = write_devices(opaque, bc, owner, &write, pa, val, align ? &alignment : NULL, observed);
    if (observed) {
        if (pa >= 0x0Eu && pa <= 0x15u)
            dsp54_ctsi_trace_write(ctsi_trace_point(bc, now), &bc->trace.ctsi, pa, val,
                                   write.top, bc->frame_tick_next, write.deadline,
                                   pa == 0x0Fu ? pa1_request_port(bc) : NULL);
        dsp54_diag_commlog_portw(now.dsp_steps, pa, val);
        if (g_hot_env.port_trace.setup && dsp54_setup_control_port(pa))
            port040b_trace(bc, now, pa, val);
    }
    if (pa == 1u || pa == 2u || pa == 4u || pa == 0x0fu)
        finish_write(bc, &write, pa, val);
}

void dsp54_bridge_port_write_dispatch(void *opaque, Dsp54BridgeCtx *bc,
                                      uint16_t pa, uint16_t val,
                                      int writer_pc_available, uint16_t writer_pc)
{
    write_port(opaque, bc, pa, val, writer_pc_available, writer_pc, false);
}

void dsp54_bridge_port_write_observed(void *opaque, Dsp54BridgeCtx *bc,
                                      uint16_t pa, uint16_t val,
                                      int writer_pc_available, uint16_t writer_pc)
{
    write_port(opaque, bc, pa, val, writer_pc_available, writer_pc, true);
}
