/* Warm-reset lifecycle for an already-owned C54x bridge. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_rf_monitor_binding.h"
#include "harness/diagnostics/dsp54_sync_probe.h"
#include "dct3_dsp54.h"
#include "mad2_dsp_c54x.h"
#include "mu4/board.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>


/* Opaque-owner P39 bind for the legacy full-reset path: resolves the
 * dispatch-fresh tick services behind the existing warm-reset bind entry.
 * The resolver is machine-owned code registered at the backend-reset
 * boundary (DEBT-DSP-002 keeps this TU free of the owner spelling), so the
 * single machine-pointer argument crosses here as an opaque cookie. Until
 * registration runs, an unregistered resolver binds zero tick services,
 * matching the historical NULL-cookie behavior. */
static DspTickServices (*g_tick_resolver)(const void *);

void c54x_backend_set_tick_resolver(DspTickServices (*fn)(const void *))
{
    g_tick_resolver = fn;
}

void c54x_backend_warm_reset_bind_p39_from_machine(Dsp54BridgeCtx *c,
                                                   const void *mach_cookie)
{
    DspTickServices tick_services = (mach_cookie && g_tick_resolver)
        ? g_tick_resolver(mach_cookie)
        : (DspTickServices){0};
    c54x_backend_warm_reset_bind_p39(c, &tick_services);
}

void c54x_backend_warm_reset(Dsp54BridgeCtx *c,
                             const DspTickServices *tick_services,
                             Dsp54MachineStamp stamp, uint16_t pc)
{
    Dsp54 *dsp;
    Dsp54Sem startup;
    Dsp54RfRuntime *rf_runtime;
    uint32_t startup_rf_epoch;
    unsigned startup_release_count;
    uint8_t selected_protocol, selected_protocol_valid;
    int cosim, commlog;
    if (!c54x_backend_can_warm_reset(c)) return;
    /* DSP reset preserves the settled PA1/PA2 handshake. Only the
     * CPU interrupt flags and execution state restart. */
    const Dsp54BridgeRequests requests = c->requests;

    dsp = c->dsp;
    startup = c->sem;
    rf_runtime = c->sem.rf_runtime;
    startup_rf_epoch = c->rf_frame_counter.counter.epoch_generation;
    startup_release_count = c->release_count;
    selected_protocol = c->selected_image_protocol;
    selected_protocol_valid = c->selected_image_protocol_valid;
    cosim = c->cosim_active;
    commlog = c->commlog;

    dsp54_sync_probe_reset();
    dsp54_ring_snapshot_invalidate();
    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){c->tick_svc.clock.rtc_mono,
                            c->tick_svc.clock.dsp_steps},
        c->sem.host_cycle, DSP54_PA09_CANCEL_RESET);
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESET,
                                      DSP54_RF_SCHEDULE_REASON_RESET);
    mad2_dsp_data_write_observers_init(dsp, NULL);
    dsp54_descriptor_oracle_retire(c);
    dsp54_rf_monitor_invalidate_core_binding(c);
    /* Reset execution registers while preserving resident DARAM/API RAM. */
    dsp54_warm_reset(dsp, pc);

    /* Retain allocation/owner prefix, clear every mutable bridge envelope. */
    struct Mu4Board *music_board = c->accessory.controller.board;
    struct DspFbus *external = c->accessory.external;
    memset(&c->p39, 0, sizeof *c - offsetof(Dsp54BridgeCtx, p39));
    mad2_dsp_c54x_bind_mu4(c, music_board);
    c->accessory.external = external;
    c->state = 1;
    c->cosim_active = cosim;
    c->commlog = commlog;
    c->release_count = startup_release_count;
    c->selected_image_protocol = selected_protocol;
    c->selected_image_protocol_valid = selected_protocol_valid;
    dsp54_accessory_power_on(&c->accessory, dsp54_bridge_accif_baud(c));
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    if (startup_rf_epoch)
        c->rf_frame_counter.counter.epoch_generation =
            startup_rf_epoch == UINT32_MAX ? 1u : startup_rf_epoch + 1u;
    dsp54_bridge_timed_output_init(&c->timed_output);
    if (dsp54_bridge_request_ports_independent(c)) {
        c->requests = requests;
        if (requests.mask_valid)
            dsp54_accessory_set_mask(&c->accessory, requests.mask);
    }
    c54x_backend_warm_reset_bind_p39(c, tick_services);

    /* Keep immutable startup policy; execution and transport state stays zero. */
#define KEEP_SEM(field) c->sem.field = startup.field
    KEEP_SEM(b195trace_on); KEEP_SEM(b195trace_lo); KEEP_SEM(b195trace_hi);
    KEEP_SEM(daramtrace_init); KEEP_SEM(daramtrace_on);
    KEEP_SEM(daramtrace_lo); KEEP_SEM(daramtrace_hi);
    KEEP_SEM(ratio_num); KEEP_SEM(ratio_den); KEEP_SEM(clock_source);
    KEEP_SEM(log); KEEP_SEM(p27_init);
    KEEP_SEM(p27_on); KEEP_SEM(p27_val); KEEP_SEM(hwtrace);
    KEEP_SEM(hwtrace_max); KEEP_SEM(hwtrace_report_max);
    KEEP_SEM(port1_addr); KEEP_SEM(port1_waddr); KEEP_SEM(port2_addr);
    KEEP_SEM(port2_waddr);
    KEEP_SEM(port_init); KEEP_SEM(rflog); KEEP_SEM(rfprodtrace);
    KEEP_SEM(fcchpairtrace); KEEP_SEM(rf_nobcchalign);
    KEEP_SEM(cobbalog); KEEP_SEM(rf_windowtrace);
#undef KEEP_SEM
    if (rf_runtime) {
        memset(rf_runtime, 0, sizeof *rf_runtime);
        rf_runtime->tx_lane_base = dsp54_bridge_tx_lane_base(
            c->selected_image_protocol_valid ? c->selected_image_protocol
                                             : DSP54_RF_PROTOCOL_UNKNOWN);
        dsp54_coded_xcch_tx_enable(&rf_runtime->coded_xcch_tx.collector);
        c->sem.rf_runtime = rf_runtime;
        mad2_dsp_data_write_observers_init(dsp, rf_runtime);
    }
    if (tick_services) c->tick_svc = *tick_services;
    dsp54_bridge_counter_power_on(c, stamp.mono_cycles);
    c54x_backend_warm_reset_rebind_oracle(c, dsp);
    dsp54_ring_snapshot_invalidate();
    ctsi_epoch_reset();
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

bool dsp54_bridge_fbus_attach(void *ctx, struct DspFbus *bus)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || (bridge->selected_image_protocol_valid && !dsp54_bridge_requests_selected(bridge)))
        return false;
    bridge->accessory.external = bus;
    return true;
}
