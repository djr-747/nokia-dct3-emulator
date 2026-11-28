/* Host-only P27 observer binding for one C54x bridge instance. */
#ifndef DSP54_RF_MONITOR_BINDING_H
#define DSP54_RF_MONITOR_BINDING_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "hw/cobba/cobba.h"
#include "gsm/radio/gsm_radio_tx_wave.h"

struct Dsp54BridgeCtx;
struct Dsp54;
struct TxEventMonitor;

#define DSP54_RF_MONITOR_BINDING_MAGIC UINT64_C(0x445350353452464D)

/* Caller-owned sidecar.  It is installed as the C54x port callback opaque
 * token while attached, so no field is added to the raw Dsp54BridgeCtx
 * snapshot.  Keep this object alive until detach and reattach it after a
 * snapshot restore in a new host process. */
typedef struct Dsp54RfMonitorBinding {
    uint64_t magic;
    struct Dsp54BridgeCtx *bridge;
    struct Dsp54 *dsp;
    const void *rf_owner;
    CobbaRfSampleObserverContext *observer;
    /* Optional sibling monitor owned by the same native per-machine
     * diagnostics sidecar.  RX never dereferences this field; TX integration
     * may pass it to its monitor-taking service seam. */
    struct TxEventMonitor *tx_monitor;
    /* Optional borrowed-block observer. Its pointer is cached into the
     * bridge's existing BTS service context; GSM sees only this narrow type. */
    GsmRadioTxIqObserver *tx_iq_observer;
} Dsp54RfMonitorBinding;

/* Safe typed view of the callback opaque token.  The byte copy avoids
 * type-punning the ordinary Dsp54BridgeCtx token when the observer is off. */
static inline Dsp54RfMonitorBinding *
dsp54_rf_monitor_binding_from_opaque(const void *opaque)
{
    uint64_t magic;

    if (!opaque)
        return NULL;
    memcpy(&magic, opaque, sizeof magic);
    return magic == DSP54_RF_MONITOR_BINDING_MAGIC
         ? (Dsp54RfMonitorBinding *)(uintptr_t)opaque : NULL;
}

/* Bind caller-owned RX/TX monitor pointers to one bridge.  `dsp` and
 * `rf_owner` are explicit composition-edge tokens; `observer->rf` must
 * identify `rf_owner`, which rejects accidental cross-machine routing.
 * Returns nonzero when the live C54x core accepts the sidecar.  The RX
 * callback remains synchronous and allocation-free.  Reattach after a
 * backend reset that recreates the C54x core. */
int dsp54_rf_monitor_attach(struct Dsp54BridgeCtx *bridge,
                            struct Dsp54 *dsp,
                            const void *rf_owner,
                            Dsp54RfMonitorBinding *binding,
                            CobbaRfSampleObserverContext *observer,
                            struct TxEventMonitor *tx_monitor);
int dsp54_rf_monitor_attach_with_tx_iq(
    struct Dsp54BridgeCtx *bridge, struct Dsp54 *dsp,
    const void *rf_owner, Dsp54RfMonitorBinding *binding,
    CobbaRfSampleObserverContext *observer,
    struct TxEventMonitor *tx_monitor,
    GsmRadioTxIqObserver *tx_iq_observer);

/* Restore the ordinary bridge opaque token and clear the caller-owned
 * sidecar.  Safe to call more than once. */
void dsp54_rf_monitor_detach(Dsp54RfMonitorBinding *binding);

#endif
