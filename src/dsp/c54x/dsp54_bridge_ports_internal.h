/* Port binding and the serial device interface. */
#pragma once

#include "dsp54_accif.h"

struct Dsp54BridgeCtx;
int dsp54_bridge_plussa_output_selected(const struct Dsp54BridgeCtx *ctx);
uint16_t c54x_port_read(void *opaque, uint16_t pa);
void c54x_port_write(void *opaque, uint16_t pa, uint16_t val);
void c54x_port_write_with_pc(void *opaque, uint16_t pa, uint16_t val,
                             uint16_t pc);
uint16_t dsp54_observed_port_read(void *opaque, uint16_t pa);
void dsp54_observed_port_write(void *opaque, uint16_t pa, uint16_t val, uint16_t pc);

struct DspHostServices;
uint32_t dsp54_bridge_accif_baud(const struct Dsp54BridgeCtx *bridge);

bool dsp54_bridge_uses_ironx(const struct Dsp54BridgeCtx *bridge);
void dsp54_bridge_irda_pins(struct Dsp54BridgeCtx *bridge, uint16_t pa, uint16_t value);
void dsp54_bridge_irda_power(void *ctx, bool on);
bool dsp54_bridge_irda_attach(void *ctx, struct DspIrda *wire);
bool dsp54_bridge_fbus_attach(void *ctx, struct DspFbus *bus);

bool dsp54_bridge_mu4_key(void *ctx, const struct DspHostServices *svc, uint8_t raw, bool down);
bool dsp54_bridge_mu4_jack(const void *ctx, Mu4Jack jack, bool *inserted);
bool dsp54_bridge_mu4_set_jack(void *ctx, Mu4Jack jack, bool inserted);
