/* The serial device receives clock and request values from the bridge owner. */
#pragma once

#include "dsp54_accif.h"

struct Dsp54BridgeCtx;
struct DspHostServices;
uint64_t dsp54_bridge_rom6_slot_deadline(const struct Dsp54BridgeCtx *bridge);
uint32_t dsp54_bridge_accif_baud(const struct Dsp54BridgeCtx *bridge);

bool dsp54_bridge_fbus_attach(void *ctx, struct DspFbus *bus);

bool dsp54_bridge_mu4_key(void *ctx, const struct DspHostServices *svc, uint8_t raw, bool down);
bool dsp54_bridge_mu4_stereo(const void *ctx, bool *inserted);
bool dsp54_bridge_mu4_set_stereo(void *ctx, bool inserted);
void dsp54_bridge_mu4_set_mono(void *ctx, bool inserted);
