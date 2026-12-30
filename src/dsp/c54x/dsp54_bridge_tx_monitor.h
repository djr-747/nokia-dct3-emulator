/* C54x transmit service and release edges. The tick owns the live
 * radio binding and the timer selects the request and report cycles. */
#ifndef DSP54_BRIDGE_TX_MONITOR_H
#define DSP54_BRIDGE_TX_MONITOR_H

#include <stdint.h>

#include "dsp/host/dsp_services.h"

struct Dsp54BridgeCtx;
struct CobbaRfOwner;
struct Dsp54;
struct TxEventMonitor;
struct CobbaRfTxTiming;
struct GsmRadioTxIqObserver;
typedef struct CobbaRfTxTiming CobbaRfTxTiming;

/* Use the tick's radio owner for clock-only and monitored service. */
int dsp54_bridge_tx_service_current(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    struct CobbaRfOwner *owner, const CobbaRfTxTiming *timing);

/* Cache the optional borrowed-block observer in the bridge-owned BTS service
 * context. Detach and snapshot restore clear/rebind this runtime pointer. */
void dsp54_bridge_tx_iq_observer_bind(
    struct Dsp54BridgeCtx *bridge,
    const struct GsmRadioTxIqObserver *observer);

/* All times are MCU cycles. The report edge can differ from air start. */
typedef struct Dsp54RachTiming {
    uint64_t request;
    uint64_t release;
    uint64_t air_start;
    uint64_t report;
} Dsp54RachTiming;

int dsp54_bridge_rach_tx(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, int ready, const uint16_t words[15],
    Dsp54RachTiming timing);

#endif /* DSP54_BRIDGE_TX_MONITOR_H */
