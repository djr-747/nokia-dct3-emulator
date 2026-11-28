/* Host-only bridge seam for the caller-owned native RF monitor binding. */
#ifndef DSP54_RF_MONITOR_BRIDGE_H
#define DSP54_RF_MONITOR_BRIDGE_H

#include "hw/cobba/cobba.h"

struct Dsp54BridgeCtx;
typedef struct Dsp54BridgeCtx Dsp54BridgeCtx;

/* Resolve the bridge and observer carried by the live C54x port token.  An
 * ordinary bridge token remains valid when the optional sidecar is disabled. */
struct Dsp54BridgeCtx *dsp54_rf_monitor_bridge_from_opaque(
    void *opaque, CobbaRfSampleObserverContext **observer);

#endif
