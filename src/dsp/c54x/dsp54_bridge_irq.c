/* Request sources and interrupt delivery. The caller supplies the
 * active pins on a DSP write. External events may target a held core. */
#include "dsp54_bridge_irq.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_hpi.h"
#include "dct3_dsp54.h"

void dsp54_bridge_requests_mcu_fiq_ack(struct Dsp54BridgeCtx *ctx,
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

void dsp54_bridge_requests_timed_output_complete(struct Dsp54BridgeCtx *ctx,
                                                Dsp54MachineStamp now)
{
    if (!dsp54_bridge_requests_selected(ctx) &&
        !dsp54_bridge_plussa_output_selected(ctx))
        return;
    /* Inferred from an observed complete output tuple. */
    const uint16_t bit = DSP54_REQUEST_OUTPUT_COMPLETE_BIT;
    uint16_t previous = dsp54_bridge_requests_assert(ctx, now, bit);
    dsp54_bridge_trace_pa1(ctx, now, DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE,
                           previous, bit, NULL);
    if (ctx == dsp54_bridge_active_ctx())
        cmdlevel_eval();
}

/* PA2 masks the peripheral inputs. It cannot clear PA1 or the CPU IFR.
 * PA1 is write-one-to-clear. Its two message strobes also signal the
 * corresponding ARM FIQ even when that request was already clear. */
void dsp54_bridge_irq_write(struct Dsp54BridgeCtx *ctx, const Dsp54IrqPins *pins,
                            Dsp54MachineStamp now, uint16_t pa, uint16_t value)
{
    uint16_t clear = value & DSP54_REQUEST_DISPATCH;
    if (!dsp54_bridge_request_ports_independent(ctx)) {
        /* Uncharacterised images retain the shared HPI registers. */
        if (pa == 2u) {
            dsp54_hpi_write_origin(pins->dsp, DSP54_HPI_PA2, value, DSP54_HPI_ORIGIN_DSP);
            cmdlevel_eval();
        } else {
            uint16_t pending = dsp54_hpi_read(pins->dsp, DSP54_HPI_PA1);
            if (pending & clear)
                dsp54_hpi_write_origin(pins->dsp, DSP54_HPI_PA1, pending & ~clear,
                                       DSP54_HPI_ORIGIN_DSP);
        }
        return;
    }
    if (pa == 2u) {
        dsp54_bridge_requests_write_pa2(ctx, value);
    } else {
        uint16_t previous = dsp54_bridge_requests_ack(ctx, clear);
        if (previous & clear & DSP54_ACCIF_P1_RX)
            dsp54_accessory_ack_rx(pins->serial, dsp54_bridge_accif_baud(ctx),
                                   now.mono_cycles);
        const DspIrq host = *pins->host;
        if (host.raise_fiq) {
            if (clear & 1u)
                host.raise_fiq(host.ctx, 0u);
            if (clear & 2u)
                host.raise_fiq(host.ctx, 1u);
        }
        if (clear)
            dsp54_bridge_trace_pa1(ctx, now, DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK,
                                   previous, value, NULL);
    }
    cmdlevel_eval();
}

/* Acknowledging IFR while an input stays high does not create another
 * edge. The sampler retains its input history across core resets. */
static void deliver(Dsp54 *dsp, int vector, Dsp54BridgeRequestEdge edge, uint64_t *count)
{
    if (edge != DSP54_REQUEST_EDGE_NONE) {
        ++*count;
        dsp54_host_interrupt_evidence(dsp, vector, edge);
    }
}

void dsp54_bridge_irq_deliver(Dsp54 *dsp, Dsp54BridgeRequests *requests,
                              uint64_t *edge_count)
{
    Dsp54BridgeRequestEdges edges =
        dsp54_bridge_requests_sample(requests, DSP54_REQUEST_DISPATCH);
    deliver(dsp, 17, edges.int1, edge_count);
    deliver(dsp, 18, edges.int2, edge_count);
    deliver(dsp, 24, edges.vec24, edge_count);
}
