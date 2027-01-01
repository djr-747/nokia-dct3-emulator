/* Cold and warm resets of a handset-owned C54x bridge. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp/host/dsp_irda.h"
#include "dsp/host/dsp_fbus.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_bridge_ctsi_registers.h"
#include "dsp/host/dsp54_reset_trace.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_rf_monitor_binding.h"
#include "dct3_dsp54.h"
#include "mad2_dsp_c54x.h"
#include "mu4/board.h"
#include "harness/d2m_observe.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/* The caller retires or resets the DSP first. Only the board, resolved
 * configuration and external connections survive both reset paths. */
static void reset_storage(Dsp54BridgeCtx *c, uint32_t startup_rf_epoch)
{
    struct Mad2 *owner = c->owner;
    Dsp54 *dsp = c->dsp;
    struct Mu4Board *music_board = c->accessory.controller.board;
    struct DspFbus *external = c->accessory.external;
    struct DspIrda *infrared = c->accessory.infrared;
    const int cosim = c->cosim_active;
    const int num = c->sem.ratio_num, den = c->sem.ratio_den;
    const uint8_t source = c->sem.clock_source;
    const Dsp54BridgeTracePolicy policy = c->trace.policy;

    memset(c, 0, sizeof *c);
    c->owner = owner;
    c->dsp = dsp;
    c->cosim_active = cosim;
    c->sem.ratio_num = num;
    c->sem.ratio_den = den;
    c->sem.clock_source = source;
    c->trace.policy = policy;
    dsp54_bridge_cobba_start(c);
    mad2_dsp_c54x_bind_mu4(c, music_board);
    c->accessory.external = external;
    c->accessory.infrared = infrared;
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    if (startup_rf_epoch)
        c->rf_frame_counter.counter.epoch_generation =
            startup_rf_epoch == UINT32_MAX ? 1u : startup_rf_epoch + 1u;
    dsp54_bridge_timed_output_init(&c->timed_output);
    c54x_backend_bind_p39(c);
}

void c54x_reset_ctx(void *ctx, const DspHostServices *svc)
{
    Dsp54BridgeCtx *c = ctx;
    const struct Dct3Machine *mach = svc ? svc->observer.mach : NULL;
    uint32_t startup_rf_epoch;
    if (!c)
        return;
    native_d2m_observer_invalidate_snapshot(mach);
    /* Re-arm lifecycle state.  A reset retires the old core immediately so no
     * asynchronous producer can observe its HPI/DARAM or pending callbacks
     * while the owning Mad2 instance is being rebuilt. */
    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){c->tick_svc.clock.rtc_mono, c->tick_svc.clock.dsp_steps},
        c->sem.host_cycle, DSP54_PA09_CANCEL_RESET);
    if (c->dsp)
        mad2_dsp_data_write_observers_init(c->dsp, NULL);
    free(c->sem.rf_runtime);
    c->sem.rf_runtime = NULL;
    startup_rf_epoch = c->rf_frame_counter.counter.epoch_generation;
    if (c->dsp) {
        dsp54_descriptor_oracle_retire(c);
        dsp54_rf_monitor_invalidate_core_binding(c);
        dsp54_destroy(c->dsp);
        c->dsp = NULL;
    }
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESET,
                                      DSP54_RF_SCHEDULE_REASON_RESET);
    reset_storage(c, startup_rf_epoch);
    dsp54_bridge_requests_init(&c->requests);
    if (svc)
        c->tick_svc.radio = svc->radio;
}

static void start_ports(Dsp54BridgeCtx *c, const Dsp54BridgeRequests *retained)
{
    c->accessory.ir_fitted = c->selected_image_protocol_valid &&
        c->owner && model_supports_irda(c->owner->model, c->selected_image_protocol);
    c->accessory.rs232_fitted = c->selected_image_protocol_valid &&
        c->selected_image_protocol == DSP54_RF_PROTOCOL_ROM4 &&
        c->owner && c->owner->model && c->owner->model->asic.has_rs232;
    dsp54_accessory_power_on(&c->accessory, dsp54_bridge_accif_baud(c));
    if (c->accessory.ir_fitted && c->owner->model->asic.irda_vr1_sw)
        dsp54_bridge_irda_power(c, ccont_vr1_on(&c->owner->ccont));
    if (!dsp54_bridge_request_ports_independent(c))
        return;
    /* Restore the request latches without replaying a PA2 write.
     * AccIF stays idle until firmware first enables RX after reset. */
    if (retained)
        c->requests = *retained;
    else
        dsp54_bridge_requests_power_on(&c->requests, dsp54_bridge_pa2_mask(c));
}

void dsp54_bridge_accif_start(Dsp54BridgeCtx *c)
{
    start_ports(c, NULL);
}

static void reset_live_core(Dsp54BridgeCtx *c,
                            const DspTickServices *tick_services,
                            Dsp54MachineStamp stamp, uint16_t pc,
                            bool power_cycle)
{
    Dsp54 *dsp;
    Dsp54RfRuntime *rf_runtime;
    uint32_t startup_rf_epoch;
    unsigned startup_release_count;
    uint8_t selected_protocol, selected_protocol_valid;
    if (!c54x_backend_can_warm_reset(c)) return;
    /* The settled PA1/PA2 handshake survives only while powered. */
    const Dsp54BridgeRequests requests = c->requests;

    dsp = c->dsp;
    rf_runtime = c->sem.rf_runtime;
    startup_rf_epoch = c->rf_frame_counter.counter.epoch_generation;
    startup_release_count = power_cycle ? 0 : c->release_count;
    selected_protocol = c->selected_image_protocol;
    selected_protocol_valid = c->selected_image_protocol_valid;

    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){c->tick_svc.clock.rtc_mono,
                            c->tick_svc.clock.dsp_steps},
        c->sem.host_cycle, DSP54_PA09_CANCEL_RESET);
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESET,
                                      DSP54_RF_SCHEDULE_REASON_RESET);
    mad2_dsp_data_write_observers_init(dsp, NULL);
    dsp54_descriptor_oracle_retire(c);
    dsp54_rf_monitor_invalidate_core_binding(c);
    if (power_cycle)
        dsp54_power_cycle(dsp);
    else
        dsp54_warm_reset(dsp, pc);

    reset_storage(c, startup_rf_epoch);
    c->state = 1;
    c->release_count = startup_release_count;
    c->selected_image_protocol = selected_protocol;
    c->selected_image_protocol_valid = selected_protocol_valid;
    start_ports(c, power_cycle ? NULL : &requests);

    if (rf_runtime) {
        /* The cancellation above belongs to this same live observer. */
        Dsp54Pa09TraceSelection trace = rf_runtime->pa09_trace;
        memset(rf_runtime, 0, sizeof *rf_runtime);
        rf_runtime->pa09_trace = trace;
        rf_runtime->tx_lane_base = dsp54_bridge_tx_lane_base(
            c->selected_image_protocol_valid ? c->selected_image_protocol
                                             : DSP54_RF_PROTOCOL_UNKNOWN);
        dsp54_coded_xcch_tx_enable(&rf_runtime->coded_xcch_tx);
        c->sem.rf_runtime = rf_runtime;
        mad2_dsp_data_write_observers_init(dsp, rf_runtime);
    }
    if (tick_services) c->tick_svc = *tick_services;
    dsp54_bridge_counter_power_on(c, stamp.mono_cycles);
    c54x_backend_warm_reset_rebind_oracle(c, dsp);
    ctsi_epoch_reset();
}

void c54x_backend_warm_reset(Dsp54BridgeCtx *c,
                             const DspTickServices *tick_services,
                             Dsp54MachineStamp stamp, uint16_t pc)
{
    reset_live_core(c, tick_services, stamp, pc, false);
}

void mad2_dsp_c54x_power_cycle(void *ctx, const DspTickServices *tick_services,
                               Dsp54MachineStamp stamp)
{
    reset_live_core(ctx, tick_services, stamp, 0, true);
}

/* External devices survive a DSP reset. Rebind them before power-on. */
bool mad2_dsp_c54x_bind_mu4(void *ctx, struct Mu4Board *board)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge)
        return false;
    dsp54_mu4_controller_bind(&bridge->accessory.controller, board);
    if (mu4_board_has_u301(board))
        bridge->accessory.link = (Dsp54Mu4Link){0};
    return true;
}

bool dsp54_bridge_uses_ironx(const Dsp54BridgeCtx *c)
{
    return c && c->accessory.ir_fitted && c->selected_image_protocol != DSP54_RF_PROTOCOL_ROM4 &&
           c->owner && c->owner->model &&
           !c->owner->model->asic.irda_vr1_sw;
}

/* ROM4 drives IRON high on DSPGenOut3. Later MADs use the opposite
 * polarity on PCMIO or leave switching to the CCONT regulator. */
void dsp54_bridge_irda_pins(Dsp54BridgeCtx *c, uint16_t pa, uint16_t value)
{
    if (!c || !c->accessory.ir_fitted)
        return;
    if (pa == DSP54_ACCIF_GENOUT && c->selected_image_protocol == DSP54_RF_PROTOCOL_ROM4)
        dsp54_accessory_ir_shutdown(&c->accessory, (value & DSP54_ACCIF_IRON) == 0);
    else if (pa == DSP54_ACCIF_PINS && dsp54_bridge_uses_ironx(c))
        dsp54_accessory_ir_shutdown(&c->accessory, (value & DSP54_ACCIF_IRONX) != 0);
}

void dsp54_bridge_irda_power(void *ctx, bool on)
{
    Dsp54BridgeCtx *c = ctx;
    dsp54_accessory_ir_shutdown(&c->accessory, !on);
}

bool dsp54_bridge_irda_attach(void *ctx, struct DspIrda *wire)
{
    Dsp54BridgeCtx *c = ctx;
    if (!c || !c->owner || !c->owner->model || !c->owner->model->asic.has_irda ||
        (c->selected_image_protocol_valid &&
         !model_supports_irda(c->owner->model, c->selected_image_protocol)))
        return false;
    if (c->accessory.infrared != wire)
        irda_set_baud(c->accessory.infrared, 0);
    c->accessory.infrared = wire;
    dsp54_accessory_ir_shutdown(&c->accessory, c->accessory.ir_shutdown);
    return true;
}

bool dsp54_bridge_fbus_attach(void *ctx, struct DspFbus *bus)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge)
        return false;
    if (bus && bus->rs232) {
        if (!bridge->owner || !bridge->owner->model || !bridge->owner->model->asic.has_rs232 ||
            (bridge->selected_image_protocol_valid &&
             bridge->selected_image_protocol != DSP54_RF_PROTOCOL_ROM4))
            return false;
    } else if (bridge->selected_image_protocol_valid && !dsp54_bridge_requests_selected(bridge) &&
               (bus || !bridge->accessory.rs232_fitted)) {
        return false;
    }
    bridge->accessory.external = bus;
    return true;
}

/* Both release edges enter the ROM reset vector. Preserve the MCU's
 * upload on every release and batch only the first cold transfer. */
static void c54x_release(Dsp54BridgeCtx *bc, const DspHostServices *svc)
{
    const uint16_t vector = 0xff80u;
    const bool cold = bc->release_count == 0;
    ++bc->release_count;
    bc->dsp_run = 1;
    bc->sem.hint_irq_seen = 0u;
    bc->cold_upload_payload = cold && dsp54_cold_upload_batch_supported(bc, svc);
    bc->cold_upload_mcu_banks = bc->cold_upload_payload ? 3u : 0u;

    if (cold) {
        /* Loader1 arrives through the normalized HPI window, including
         * on handsets with an aliased upload address. Never seed it here. */
        const uint16_t first = dsp54_hpi_read(bc->dsp, 0x00010e00u);
        const bool missing = first != 0xf7bbu;
        if (missing || bc->trace.policy.ports.log) {
            const Dsp54ResetTraceEvent loader = {
                .kind = missing ? DSP54_RESET_TRACE_LOADER_MISSING
                                : DSP54_RESET_TRACE_LOADER_PRESENT,
                .dsp_word = first,
            };
            dsp54_reset_trace_emit(&loader);
        }
        dsp54_cold_release(bc->dsp, vector);
    } else {
        dsp54_warm_reset(bc->dsp, vector);
    }

    if (bc->trace.policy.ports.log) {
        const Dsp54ResetTraceEvent event = {
            .kind = cold ? DSP54_RESET_TRACE_RELEASED : DSP54_RESET_TRACE_WARM_BOOT,
            .dsp_steps = svc->clock.dsp_steps,
            .release_count = bc->release_count,
            .warm_pc = vector,
        };
        dsp54_reset_trace_emit(&event);
    }
}

/* Every HOLD write invalidates pending peripheral transactions, even
 * while already held. Only a falling edge starts a new hold interval. */
static void c54x_hold(Dsp54BridgeCtx *bc, const DspHostServices *svc)
{
    if (bc->sem.rf_runtime)
        dsp54_coded_xcch_tx_cancel_pending(
            &bc->sem.rf_runtime->coded_xcch_tx);
    ctsi_epoch_reset();
    c54x_reset_radio_interface(bc);
    dsp54_hpi_resident_reset(bc);
    bc->cold_upload_payload = 0;
    bc->cold_upload_mcu_banks = 0u;

    if (!bc->dsp_run)
        return;
    bc->dsp_run = 0;
    if (bc->trace.policy.ports.log) {
        const Dsp54ResetTraceEvent event = {
            .kind = DSP54_RESET_TRACE_HELD,
            .dsp_steps = svc->clock.dsp_steps,
        };
        dsp54_reset_trace_emit(&event);
    }
}

void c54x_write_reset_control(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                              uint32_t addr, int size, uint32_t value)
{
    /* Only bit 0 of the low byte drives DSPRESETCTRL in co-simulation. */
    if (bc->trace.policy.ports.log) {
        Dsp54ResetTraceEvent event = {0};
        event.kind = DSP54_RESET_TRACE_RESET_CTRL;
        event.dsp_steps = svc->clock.dsp_steps;
        event.addr = addr;
        event.value = (uint16_t)value;
        event.size = size;
        dsp54_reset_trace_emit(&event);
    }
    if (addr == 0x00020002u) {
        if (!(value & 1u))
            c54x_hold(bc, svc);
        else if (!bc->dsp_run)
            c54x_release(bc, svc);
    }
}
