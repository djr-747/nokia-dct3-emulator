/* Finite RF captures and the transition from frequency acquisition to SCH. */
#include "dsp54_bridge_rx.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_ctsi_registers.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_hot_env.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_bridge_rf_counter.h"

void dsp54_rx_latch(const Dsp54RxCapture *port, GsmRadioCaptureGeometry geometry,
                    CobbaRfSampleObserverContext *monitor)
{
    CobbaRfOwner *owner = port->owner;
    CobbaRfCaptureSetupState before;
    bool trace = g_hot_env.rf_capture_setup32 && rf_capture_setup_trace_take(port->now);
    if (trace)
        cobba_rf_capture_setup_state(owner, &before);

    /* A new P04 replaces the previous image and any unfinished transfer. */
    port->sequence->capture_step = 0u;
    CobbaRfLatchResult result = cobba_rf_latch_frame_capture_with_observer(
        owner, cobba_rf_receiver_channel(owner), geometry, monitor);
    if (cobba_rf_xcch_pending(owner))
        cobba_rf_align_next_xcch(owner);
    rf_capture_lifecycle_emit(port->now, owner, "p04-latch", "capture-latched");
    *port->readout_armed = 0;
    if (trace)
        dsp54_rx_trace_latch(port, &before, result);
}

static Dsp54RxEdge capture_edge(const Dsp54RxCapture *port)
{
    return (Dsp54RxEdge){
        .rtc = port->now.mono_cycles, .steps = port->now.dsp_steps,
        .qs = port->now.mono_cycles / GSM_QS_PER_MCU_CYCLE,
        .p03 = port->gate, .p04 = port->profile
    };
}

/* The last P29 after FCCH arms the SCH window. P03 close and the
 * subsequent PA1 message complete the handoff to the serving clock. */
static void acquire(const Dsp54RxCapture *port, uint16_t value)
{
    Dsp54RxSequence *rx = port->sequence;
    uint16_t previous = rx->acquisition_step;
    bool terminal = ctsi_capture_p29_sequence_advance(&rx->acquisition_step, value,
                                                       port->gate & 1u, port->profile);
    if (g_hot_env.ctsi_fcch_epoch_trace)
        dsp54_rx_trace_acquisition(port->core, capture_edge(port), value, previous,
                                   rx->acquisition_step, terminal);
    if (!terminal || !ctsi_fcch_epoch_commit(port->now, rx->origin_qs))
        return;

    rx->capture_selected = 1u;
    CobbaRfContractState before, after;
    bool trace = dsp54_diag_rf_alignment_snapshot(&before);
    cobba_rf_align_sch(port->owner);
    if (trace && dsp54_diag_rf_alignment_snapshot(&after))
        dsp54_diag_rf_alignment_trace_emit(
            "p29-align", port->host_cycle, port->now.dsp_steps, port->now.mono_cycles,
            port->gate, port->gate, port->profile, value, capture_edge(port).qs,
            rx->origin_qs, port->owner->radio->legacy_rf_rx_window ? 56u : 0u, &before, &after);
    cobba_meas_join_update(port->bridge, port->owner->handset->synth_arfcn);
    rx->epoch = FCCH_EPOCH_COMMITTED;
    if (g_hot_env.ctsi_fcch_epoch_trace)
        dsp54_trace_rx_sch(capture_edge(port));
}

void dsp54_rx_advance(const Dsp54RxCapture *port, uint16_t value)
{
    Dsp54RxSequence *rx = port->sequence;
    if (rx->epoch == FCCH_EPOCH_READY)
        acquire(port, value);

    Dsp54RxTransfer transfer = dsp54_rx_update(rx, value, port->gate & 1u, port->profile);
    if ((transfer.image || transfer.sweep) && g_hot_env.ctsi_p29_sweep_trace)
        dsp54_trace_rx_progress(capture_edge(port), value, transfer.image, transfer.sweep);
    rf_capture_setup_trace_p29(port->now, port->owner, value, transfer.previous, transfer.capture);

    /* A committed SCH window already has its own live deadline. */
    if (g_hot_env.rf_capture_setup32 && transfer.capture &&
        rx->epoch != FCCH_EPOCH_COMMITTED && !*port->readout_armed &&
        cobba_rf_latched_capture_setup_arm(port->owner))
        dsp54_rx_trace_arm(port, transfer.previous);
}
