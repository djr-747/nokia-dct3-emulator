#ifndef DSP54_RF_SIGNAL_JOIN_BRIDGE_H
#define DSP54_RF_SIGNAL_JOIN_BRIDGE_H

#include <stdint.h>

struct CobbaRfSampleObserverContext;

/* Resolve the dedicated, host-only join context for one active bridge/RF
 * owner.  The context is created only when private observation and the
 * explicit RF-signal-join switch are enabled; it never owns DSP port hooks. */
struct CobbaRfSampleObserverContext *dsp54_rf_signal_join_observer(
    void *bridge_key, void *dsp_key, void *rf_key,
    uint32_t counter_epoch);

#endif /* DSP54_RF_SIGNAL_JOIN_BRIDGE_H */
