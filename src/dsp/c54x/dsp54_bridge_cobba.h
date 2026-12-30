/* Private COBBA adapter state shared by the C54x bridge components. */
#ifndef DSP54_BRIDGE_COBBA_H
#define DSP54_BRIDGE_COBBA_H

#include "dsp54_machine_stamp.h"
#include <stdint.h>

#include "dsp54_cobba_registers.h"
#include "dsp54_cobba_strobe.h"
#include "dsp54_codec.h"

struct Dsp54BridgeCtx;
/* Initialise untouched banks at attachment, reset or legacy restore. */
void dsp54_bridge_cobba_start(struct Dsp54BridgeCtx *ctx);
uint16_t dsp54_bridge_cobba_read(struct Dsp54BridgeCtx *ctx, uint16_t port);
void dsp54_bridge_cobba_write(struct Dsp54BridgeCtx *ctx, uint16_t port, uint16_t value);
void dsp54_observed_cobba_write(struct Dsp54BridgeCtx *ctx, uint16_t port, uint16_t value);

/* Sample the tuned channel at synthesiser and SCH handoff edges. */
void cobba_meas_join_update(struct Dsp54BridgeCtx *ctx, uint16_t channel);

/* The ROM chooses and acknowledges its slot at 0x195D. The strobe
 * completes even on dead air and leaves the firmware pointer alone. */
#define COBBA_MEAS_ENGINE_DONE_BITS 0x0300u
void cobba_meas_engine_drain(struct Dsp54BridgeCtx *ctx, uint32_t clock);

struct CobbaRfOwner;
Dsp54CodecPort dsp54_bridge_codec_port(struct Dsp54BridgeCtx *bridge);
/* Service the enabled codec once after a running DSP grant. */
void dsp54_bridge_codec_service(struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                                struct CobbaRfOwner *owner);

uint8_t c54x_cobba_pdata(const void *ctx);
uint16_t c54x_cobba_audio_control(const void *ctx);

#endif
