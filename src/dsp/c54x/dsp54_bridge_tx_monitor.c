/* Native C54x TX observer adapter.  This TU is deliberately limited to
 * public bridge, radio, and monitor seams; tick.c retains timing/order only. */
#include "dsp54_bridge_tx_monitor.h"

#include "dct3_dsp54.h"
#include "dsp54_rf_monitor_binding.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/radio_api.h"
#include "mad2/cobba.h"

static struct TxEventMonitor *dsp54_bridge_tx_monitor_for(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp)
{
    Dsp54RfMonitorBinding *binding;
    void *opaque;

    if (!bridge || !dsp)
        return NULL;
    opaque = dsp54_port_opaque(dsp);
    if (!opaque || opaque == (const void *)bridge)
        return NULL;
    binding = dsp54_rf_monitor_binding_from_opaque(opaque);
    if (!binding || binding->bridge != bridge)
        return NULL;
    return binding->tx_monitor;
}

int dsp54_bridge_tx_service_current(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    CobbaRfOwner *owner, const CobbaRfTxTiming *timing)
{
    if (!owner || !owner->radio || !timing)
        return 0;
    /* Clock-only service cannot publish events. Resolve the borrowed
     * monitor only when a full service is due. */
    if (cobba_rf_tx_try_clock_only(owner->radio, owner->observer, timing))
        return 1;
    return cobba_rf_tx_service_observed(
        owner, timing, dsp54_bridge_tx_monitor_for(bridge, dsp));
}

int dsp54_bridge_rach_tx(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, int ready, const uint16_t words[15],
    Dsp54RachTiming timing)
{
    /* Zero means no release, -1 means a payload without a paired 01F4. */
    if (ready <= 0)
        return 0;
    CobbaRfOwner owner = cobba_rf_owner_from_radio(radio);
    if (!owner.radio || !owner.radio->on)
        return 0;
    return cobba_rf_rach_p27_tx_at_with_report(
        &owner, words, timing.request, timing.release, timing.air_start,
        timing.report, dsp54_bridge_tx_monitor_for(bridge, dsp));
}
