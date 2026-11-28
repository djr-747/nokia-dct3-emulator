/* Public TX observer seam for the native C54x bridge.  The implementation
 * owns the composition from the existing radio port to the narrowed TX
 * service port; the tick keeps only ordering and timing decisions. */
#ifndef DSP54_BRIDGE_TX_MONITOR_H
#define DSP54_BRIDGE_TX_MONITOR_H

#include <stdint.h>

#include "dsp/host/dsp_services.h"

struct Dsp54BridgeCtx;
struct Dsp54;
struct TxEventMonitor;
struct CobbaRfTxTiming;
struct GsmRadioTxIqObserver;
typedef struct CobbaRfTxTiming CobbaRfTxTiming;

/* Roll a caller-owned local TX epoch strictly past the current host cycle.
 * The helper mutates only the supplied epoch fields and has no process state. */
int dsp54_bridge_tx_epoch_advance(
    int freeframe_enabled, int epoch_valid, uint64_t *epoch_next,
    unsigned *epoch_generation, uint64_t now_cycle, uint64_t period);

/* Service exactly one already-timed native TX boundary.  A NULL monitor uses
 * the legacy service entry point byte-for-byte; an attached monitor takes the
 * same typed radio port through the observer-aware service entry point. */
int dsp54_bridge_tx_service(
    const DspRadioPort *radio, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor);

/* Boundary wrapper that resolves the caller-owned sidecar and dispatches the
 * same service while keeping the tick free of monitor plumbing. */
int dsp54_bridge_tx_service_current(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, const CobbaRfTxTiming *timing);

/* Cache the optional borrowed-block observer in the bridge-owned BTS service
 * context. Detach and snapshot restore clear/rebind this runtime pointer. */
void dsp54_bridge_tx_iq_observer_bind(
    struct Dsp54BridgeCtx *bridge,
    const struct GsmRadioTxIqObserver *observer);

/* Release one completed P27 transaction with explicit physical air start.
 * The helper keeps the aggregate-to-port composition beside TX service. */
int dsp54_bridge_rach_tx(
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle, struct TxEventMonitor *monitor);

/* Same boundary with the already-selected RA_INFO/op84 source cycle.  The
 * caller supplies provenance once; the GSM/RACH layer never reclassifies it. */
int dsp54_bridge_rach_tx_with_report(
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle,
    uint64_t report_cycle, struct TxEventMonitor *monitor);

int dsp54_bridge_rach_tx_current(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle);

int dsp54_bridge_rach_tx_current_with_report(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle,
    uint64_t report_cycle);

#endif /* DSP54_BRIDGE_TX_MONITOR_H */
