#ifndef DSP54_BRIDGE_TICK_EMPTY_RF_H
#define DSP54_BRIDGE_TICK_EMPTY_RF_H

#include "dsp54_machine_stamp.h"
#include "dsp54_bridge_rf_counter.h"
#include "gsm/radio/clocks.h"

#include <stdbool.h>

static inline bool c54x_rf_frame_period(const Dsp54BridgeRfCounter *fc)
{
    const uint32_t period = (uint32_t)fc->counter.top + 1u;
    return period == GSM_QS_PER_FRAME ||
           (fc->frame_anchor_epoch &&
            (period == GSM_QS_PER_FRAME - 1u || period == GSM_QS_PER_FRAME + 1u));
}

/* A scan period can raise its slot interrupt, but only a live GSM frame
 * or a continuous trim of that frame can publish the TX clock. */
static inline bool c54x_scan_period(const Dsp54BridgeRfCounter *fc)
{
    return fc->counter.configured && fc->counter.valid &&
           !c54x_rf_frame_period(fc);
}

struct Dsp54BridgeCtx;
struct CobbaRfOwner;
struct CobbaRfTxTiming;

int dsp54_bridge_slottimer_due(struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now);
int c54x_native_tx_timing(struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                          struct CobbaRfTxTiming *out);
int c54x_native_tx_timing_or_service_empty(struct Dsp54BridgeCtx *bridge,
                                          Dsp54MachineStamp now, struct CobbaRfOwner *owner,
                                          struct CobbaRfTxTiming *timing);

#endif
