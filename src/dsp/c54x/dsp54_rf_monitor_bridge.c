/* Host-only native RF monitor binding and port-token projection. */
#include "dsp54_rf_monitor_binding.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dct3_dsp54.h"

#include <string.h>

/* Narrow callback boundary: this TU never reaches Dsp54BridgeCtx layout. */
extern uint16_t c54x_port_read(void *opaque, uint16_t pa);
extern void c54x_port_write_with_pc(void *opaque, uint16_t pa, uint16_t val,
                                    uint16_t pc);
extern Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);

struct Dsp54BridgeCtx *dsp54_rf_monitor_bridge_from_opaque(
    void *opaque, CobbaRfSampleObserverContext **observer)
{
    Dsp54RfMonitorBinding *binding =
        dsp54_rf_monitor_binding_from_opaque(opaque);
    int had_binding_token = binding != NULL;

    /* A reset or teardown can restore the ordinary bridge token while a
     * caller-owned sidecar still exists.  Only trust a sidecar that is the
     * token currently installed on its live core. */
    if (binding && (!binding->bridge || !binding->dsp ||
                    dsp54_port_opaque(binding->dsp) != opaque))
        binding = NULL;

    if (observer)
        *observer = binding ? binding->observer : NULL;
    if (binding && binding->bridge)
        return binding->bridge;
    if (had_binding_token)
        return dsp54_bridge_active_ctx();
    if (opaque)
        return (struct Dsp54BridgeCtx *)opaque;
    return dsp54_bridge_active_ctx();
}

int dsp54_rf_monitor_attach(Dsp54BridgeCtx *bridge,
                            Dsp54 *dsp,
                            const void *rf_owner,
                            Dsp54RfMonitorBinding *binding,
                            CobbaRfSampleObserverContext *observer,
                            struct TxEventMonitor *tx_monitor)
{
    return dsp54_rf_monitor_attach_with_tx_iq(
        bridge, dsp, rf_owner, binding, observer, tx_monitor, NULL);
}

int dsp54_rf_monitor_attach_with_tx_iq(
    Dsp54BridgeCtx *bridge, Dsp54 *dsp, const void *rf_owner,
    Dsp54RfMonitorBinding *binding,
    CobbaRfSampleObserverContext *observer,
    struct TxEventMonitor *tx_monitor,
    GsmRadioTxIqObserver *tx_iq_observer)
{
    Dsp54RfMonitorBinding *installed;

    if (!bridge || !dsp || !rf_owner || !binding || !observer ||
        observer->rf != rf_owner)
        return 0;

    installed = dsp54_rf_monitor_binding_from_opaque(
        dsp54_port_opaque(dsp));
    /* A live sidecar already installed on this core owns the callback slot.
     * Reject a second object so its later detach cannot restore over the
     * first object.  Callers must detach explicitly before replacement. */
    if (installed && installed != binding)
        return 0;
    if (binding->magic == DSP54_RF_MONITOR_BINDING_MAGIC &&
        (binding->bridge != bridge || binding->dsp != dsp ||
         binding->rf_owner != rf_owner || binding->observer != observer))
            return 0;
    binding->magic = DSP54_RF_MONITOR_BINDING_MAGIC;
    binding->bridge = bridge;
    binding->dsp = dsp;
    binding->rf_owner = rf_owner;
    binding->observer = observer;
    binding->tx_monitor = tx_monitor;
    binding->tx_iq_observer = tx_iq_observer;
    dsp54_bridge_tx_iq_observer_bind(bridge, tx_iq_observer);
    dsp54_set_port_io_with_pc(dsp, c54x_port_read,
                              c54x_port_write_with_pc, binding);
    return 1;
}

void dsp54_rf_monitor_detach(Dsp54RfMonitorBinding *binding)
{
    Dsp54 *dsp;

    if (!binding || binding->magic != DSP54_RF_MONITOR_BINDING_MAGIC)
        return;
    dsp = binding->dsp;
    dsp54_bridge_tx_iq_observer_bind(binding->bridge, NULL);
    if (binding->observer)
        cobba_rf_sample_observer_context_init(binding->observer, NULL, NULL);
    if (dsp && dsp54_port_opaque(dsp) == binding)
        dsp54_set_port_io_with_pc(dsp, c54x_port_read,
                                  c54x_port_write_with_pc,
                                  binding->bridge);
    memset(binding, 0, sizeof *binding);
}
