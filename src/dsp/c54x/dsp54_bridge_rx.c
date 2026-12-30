/* COBBA receive FIFO and finite capture handoff on DSP port 27. */
#include "dsp54_bridge_rx.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_diag_rx_conjugation.h"
#include <string.h>

/* Completion of the P04/P29 envelope arms one transfer. Only the first
 * subsequent read switches to the latched image. Never replace a queued
 * word just because the receiver has since tuned to a different channel. */
static void start_readout(const Dsp54RxPort *port)
{
    CobbaRfOwner *owner = port->owner;
    CobbaRfCaptureSetupState setup;
    unsigned activated = 0, discarded = 0;

    cobba_rf_capture_setup_state(owner, &setup);
    if (!*port->readout_armed && port->streaming && setup.setup_pending &&
        cobba_rf_latched_capture_available(owner)) {
        rf_capture_lifecycle_emit(port->now, owner, "p27-capture-read", "first-finite-read");
        unsigned offset = !setup.token_assignment_generation && port->setup_image ? 0u : 32u;
        cobba_rf_fifo_flush_capture(owner);
        *port->readout_armed = cobba_rf_activate_latched_capture_offset(owner, offset);
        if (*port->readout_armed) {
            activated = 1;
            dsp54_rx_trace_capture(port);
            if (port->setup32 && setup.token_assignment_generation &&
                cobba_rf_latched_capture_setup_discard(owner, 32u)) {
                discarded = 1;
                dsp54_rx_trace_discard(port);
            }
        }
    }
    rf_capture_setup_trace_p27(port->now, owner, &setup, activated, discarded);
}

static uint16_t delivered_word(const Dsp54RxPort *port, const CobbaRfSampleResult *sample)
{
    Dsp54DiagRxConjugationState *rx = port->conjugation;
    if (!rx || !rx->enabled)
        return sample->value;
    int16_t input;
    memcpy(&input, &sample->value, sizeof input);
    int16_t output = input;
    int selected = dsp54_diag_rx_conjugation_apply(
        rx, port->host_cycle,
        sample->reason == COBBA_RF_SAMPLE_REASON_FIFO &&
            sample->source == COBBA_RF_SAMPLE_SOURCE_FIFO &&
            (sample->status & COBBA_RF_SAMPLE_STATUS_FIFO),
        (sample->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) != 0u,
        (sample->status & (COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC |
                           COBBA_RF_SAMPLE_STATUS_CAPTURE)) != 0u,
        sample->source_arfcn, sample->source_pos, input, &output, NULL, NULL);
    return selected ? (uint16_t)output : sample->value;
}

static bool direct_read(const CobbaRfOwner *owner)
{
    return owner->handset && owner->handset->rx_enabled &&
        !owner->handset->fifo_count && !owner->handset->fifo_clocked;
}

static uint16_t receive(const Dsp54RxPort *port, CobbaRfSampleObserverContext *monitor)
{
    CobbaRfOwner *owner = port->owner;
    /* An autonomous PA09 opportunity owns the next block. An empty FIFO
     * before the first clock cannot start a reset or unprogrammed receiver. */
    if (owner->handset && owner->handset->rx_enabled &&
        dsp54_bridge_pa09_probe_phase_capture_pending(port->bridge))
        return 0;
    if (direct_read(owner) &&
        (dsp54_bridge_pa09_probe_phase_deferred(port->bridge) ||
         dsp54_bridge_rx_path(port->bridge) != DSP54_RX_NORMAL))
        return 0;

    if (cobba_rf_latched_capture_setup_pending(owner))
        start_readout(port);
#if C54X_DIAGNOSTIC_BUILD
    Dsp54RfScheduleSnapshot before = dsp54_bridge_rf_schedule_snapshot(port->bridge);
    uint32_t count = owner->handset->fifo_count;
    uint32_t generation = owner->handset->fifo_block_generation;
#endif
    /* Recheck after activation. A clocked empty FIFO reports an underrun,
     * whereas the direct path alone can request a fresh sample. */
    if (direct_read(owner))
        dsp54_rf_synth_require_receiver(port->bridge, "p27-direct");
    /* Preserve the live tune, including channel zero and unresolved states.
     * FIFO words retain the channel on which they were clocked. */
    uint16_t channel = cobba_rf_receiver_channel(owner);
    CobbaRfSampleResult sample = cobba_rf_sample_result(owner, channel, monitor);
    uint16_t word = delivered_word(port, &sample);
#if C54X_DIAGNOSTIC_BUILD
    bool consumed = sample.reason != COBBA_RF_SAMPLE_REASON_RX_CLOSED &&
        sample.reason != COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN;
    bool fifo = sample.reason == COBBA_RF_SAMPLE_REASON_FIFO &&
        (sample.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
    dsp54_bridge_rf_schedule_fifo(port->bridge, DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER,
        before, port->host_cycle, port->now.mono_cycles, port->now.dsp_steps,
        fifo ? sample.source_block : 0u, fifo ? count : 0u,
        fifo ? owner->handset->fifo_count : 0u, fifo ? generation : 0u,
        fifo ? owner->handset->fifo_block_generation : 0u,
        0u, 0u, consumed, fifo, fifo);
#endif
    if (port->source_trace)
        p27_source_trace(port->now, &sample);
    if (sample.reason == COBBA_RF_SAMPLE_REASON_FIFO)
        dsp54_bridge_pa09_probe_acquisition_drain(port->bridge, owner);
    dsp54_rx_trace_word(port, word);
    return word;
}

uint16_t dsp54_rx_port_read(const Dsp54RxPort *port,
                            CobbaRfSampleObserverContext *monitor)
{
    CobbaRfOwner *owner = port->owner;
    if (monitor && !monitor->observer)
        monitor = NULL;

    /* The explicit diagnostic input must validate before the first pop.
     * A mismatch stops the diagnostic run without a physical fallback. */
    dsp54_descriptor_oracle_guard_p27(port->bridge, port->core, owner, port->now.mono_cycles);
    if (cobba_rf_diagnostic_window_pending(owner)) {
        CobbaRfSampleResult sample = cobba_rf_sample_result(owner, 0xffffu, monitor);
        if (port->source_trace)
            p27_source_trace(port->now, &sample);
        return sample.value;
    }
    if (owner->radio && cobba_rf_enabled(owner))
        return receive(port, monitor);
#if C54X_DIAGNOSTIC_BUILD
    dsp54_bridge_rf_schedule_fifo(port->bridge, DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER,
        dsp54_bridge_rf_schedule_snapshot(port->bridge), port->host_cycle,
        port->now.mono_cycles, port->now.dsp_steps, 0u, 0u, 0u, 0u, 0u,
        0u, 0u, 0, 0, 0);
#endif
    if (monitor)
        cobba_rf_sample_observe_returned(owner, 0, COBBA_RF_SAMPLE_STATUS_DISABLED, monitor);
    return 0;
}
