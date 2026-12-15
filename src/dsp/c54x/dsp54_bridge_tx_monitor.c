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

static uint64_t tx_frame_roll_strict(uint64_t deadline, uint64_t now,
                                     uint64_t period)
{
    uint64_t elapsed;
    uint64_t steps;

    if (!period || deadline > now)
        return deadline;
    elapsed = now - deadline;
    steps = elapsed / period + 1u;
    if (steps > (UINT64_MAX - deadline) / period)
        return UINT64_MAX;
    return deadline + steps * period;
}

int dsp54_bridge_tx_epoch_advance(
    int freeframe_enabled, int epoch_valid, uint64_t *epoch_next,
    unsigned *epoch_generation, uint64_t now_cycle, uint64_t period)
{
    uint64_t old_next;
    uint64_t next;

    if (!freeframe_enabled || !epoch_valid || !epoch_next ||
        !epoch_generation || !period || !*epoch_next)
        return 0;
    old_next = *epoch_next;
    next = tx_frame_roll_strict(old_next, now_cycle, period);
    if (next != old_next) {
        *epoch_next = next;
        ++*epoch_generation;
    }
    return 1;
}

static inline int dsp54_bridge_tx_service_bound(
    const DspRadioPort *radio, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor,
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp)
{
    GsmRadioTxServicePort tx_port;

    if (!radio || !radio->rf || !timing)
        return 0;
    if (cobba_rf_tx_try_clock_only(&radio->rf->radio,
                                   &radio->rf->observer, timing))
        return 1;
    /* Clock-only service never publishes TX events. Resolve the live
     * binding only when the full service may use the monitor. */
    if (bridge)
        monitor = dsp54_bridge_tx_monitor_for(bridge, dsp);
    if (!monitor) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(radio->rf);
        return cobba_rf_tx_service(&cobba_owner, timing);
    }
    tx_port = (GsmRadioTxServicePort){
        &radio->rf->bts, &radio->rf->radio, &radio->rf->handset,
        &radio->rf->observer, &radio->rf->bts_on, &radio->rf->bts_phase_qs,
        &radio->rf->ctsi_oracle, &radio->rf->ctsi_bcch_sch,
        &radio->rf->log_on, &radio->rf->lcg
    };
    return cobba_rf_tx_service_with_monitor(&tx_port, timing, monitor);
}

int dsp54_bridge_tx_service(
    const DspRadioPort *radio, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor)
{
    return dsp54_bridge_tx_service_bound(radio, timing, monitor, NULL, NULL);
}

int dsp54_bridge_tx_service_current(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, const CobbaRfTxTiming *timing)
{
    return dsp54_bridge_tx_service_bound(radio, timing, NULL, bridge, dsp);
}

int dsp54_bridge_rach_tx_with_report(
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle,
    uint64_t report_cycle, struct TxEventMonitor *monitor)
{
    /* dsp54_p27_tx_release() returns 1 only for a release paired with a
     * valid 01F4 request; zero means no active transaction and -1 means the
     * P27 payload was committed without that request.  The legacy tick
     * forwarded only the strictly positive result, so preserve that gate
     * here instead of treating every nonzero value as ready. */
    if (!radio || !radio->rf || ready <= 0 || !radio->rf->radio.on)
        return 0;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(radio->rf);
    cobba_owner.bts_locked = &(bts_locked);
    cobba_owner.bts_lock_fn = &(bts_lock_fn);
    cobba_owner.bts_lock_read = &(bts_lock_read);
    return cobba_rf_rach_p27_tx_at_with_report(
        &cobba_owner, words, request_cycle, release_cycle, air_start_cycle,
        report_cycle, monitor);
}

int dsp54_bridge_rach_tx(
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle, struct TxEventMonitor *monitor)
{
    return dsp54_bridge_rach_tx_with_report(
        radio, ready, bts_locked, bts_lock_fn, bts_lock_read, words,
        request_cycle, release_cycle, air_start_cycle, air_start_cycle, monitor);
}

int dsp54_bridge_rach_tx_current(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle)
{
    return dsp54_bridge_rach_tx_current_with_report(
        bridge, dsp, radio, ready, bts_locked, bts_lock_fn, bts_lock_read,
        words, request_cycle, release_cycle, air_start_cycle, air_start_cycle);
}

int dsp54_bridge_rach_tx_current_with_report(
    const struct Dsp54BridgeCtx *bridge, const struct Dsp54 *dsp,
    const DspRadioPort *radio, int ready, int bts_locked,
    uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle,
    uint64_t release_cycle, uint64_t air_start_cycle,
    uint64_t report_cycle)
{
    return dsp54_bridge_rach_tx_with_report(
        radio, ready, bts_locked, bts_lock_fn, bts_lock_read, words,
        request_cycle, release_cycle, air_start_cycle, report_cycle,
        dsp54_bridge_tx_monitor_for(bridge, dsp));
}
