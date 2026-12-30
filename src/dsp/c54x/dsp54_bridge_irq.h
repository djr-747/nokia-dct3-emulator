/* Interrupt sources and the two peripheral request ports. */
#ifndef DSP54_BRIDGE_IRQ_H
#define DSP54_BRIDGE_IRQ_H

#include "dsp54_bridge_requests.h"
#include "dsp54_machine_stamp.h"
#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp/host/dsp_services.h"

struct Dsp54;
struct Dsp54AccessoryPort;
struct Dsp54BridgeCtx;
struct Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);

/* Request adapters own protocol selection, diagnostics and fault policy. */
int dsp54_bridge_requests_selected(const struct Dsp54BridgeCtx *ctx); /* ROM5/6 policy. */
uint16_t dsp54_bridge_pa2_mask(const struct Dsp54BridgeCtx *ctx);
int dsp54_bridge_request_ports_independent(const struct Dsp54BridgeCtx *ctx);
void dsp54_bridge_interrupt(struct Dsp54BridgeCtx *ctx, int vec);
uint16_t dsp54_bridge_requests_read_pa1(const struct Dsp54BridgeCtx *ctx);
void dsp54_bridge_trace_pa1(
    struct Dsp54BridgeCtx *bc, Dsp54MachineStamp now, Dsp54RfCounterP01Cause cause,
    uint16_t previous, uint16_t input, const DspFiqAckEvent *ack);
int dsp54_bridge_requests_read_pa2(struct Dsp54BridgeCtx *ctx,
                                  Dsp54MachineStamp now, uint16_t *mask);
void dsp54_bridge_requests_write_pa2(struct Dsp54BridgeCtx *ctx, uint16_t mask);
uint16_t dsp54_bridge_requests_assert(struct Dsp54BridgeCtx *ctx,
                                     Dsp54MachineStamp now,
                                     uint16_t source_bits);
uint16_t dsp54_bridge_requests_ack(struct Dsp54BridgeCtx *ctx,
                                  uint16_t acknowledge_bits);
void dsp54_bridge_requests_mcu_fiq_ack(struct Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      const DspFiqAckEvent *event);
void dsp54_bridge_requests_timed_output_complete(struct Dsp54BridgeCtx *ctx,
                                                Dsp54MachineStamp now);

/* Electrical connections used by a synchronous DSP port write. */
typedef struct {
    struct Dsp54 *dsp;
    struct Dsp54AccessoryPort *serial;
    const DspIrq *host;
} Dsp54IrqPins;

void dsp54_bridge_irq_write(struct Dsp54BridgeCtx *ctx, const Dsp54IrqPins *pins,
                            Dsp54MachineStamp now, uint16_t pa, uint16_t value);
void dsp54_bridge_irq_deliver(struct Dsp54 *dsp, Dsp54BridgeRequests *requests,
                              uint64_t *edge_count);
void cmdlevel_eval(void);

#endif
