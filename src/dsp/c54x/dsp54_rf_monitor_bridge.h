/* Host-only bridge seam for the caller-owned native RF monitor binding. */
#ifndef DSP54_RF_MONITOR_BRIDGE_H
#define DSP54_RF_MONITOR_BRIDGE_H

#include "hw/cobba/cobba.h"

typedef struct Dsp54BridgeCtx Dsp54BridgeCtx;

/* Install the configured port callbacks with a direct or monitored token. */
struct Dsp54;
void dsp54_bridge_connect_ports(struct Dsp54 *core, const struct Dsp54BridgeCtx *bridge,
                                void *token);

/* Resolve the bridge and observer carried by the live C54x port token.  An
 * ordinary bridge token remains valid when the optional sidecar is disabled. */
struct Dsp54BridgeCtx *dsp54_rf_monitor_bridge_from_opaque(
    void *opaque, CobbaRfSampleObserverContext **observer);

#endif
